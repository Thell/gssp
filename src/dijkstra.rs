// dijkstra.rs

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::hash::Hash;

use fixedbitset::FixedBitSet;
use hashbrown::hash_map::{
    Entry::{Occupied, Vacant},
    HashMap,
};
use nohash_hasher::IntSet;
use petgraph::algo::Measure;
use petgraph::graph::NodeIndex;
use petgraph::prelude::*;
use petgraph::stable_graph::StableDiGraph;
use petgraph::visit::{IntoEdgesDirected, VisitMap, Visitable};

use crate::new_common::{ExplorationData, PDBatchGenerator, canonicalize_pairs};
use crate::scored::MinScored; // for petgraph

pub struct DijkstraRouter {
    pub exploration_data: ExplorationData,

    // PD generator
    batch_generator: PDBatchGenerator,

    // Bi-directional Dijkstra
    pub graph: StableDiGraph<usize, usize>,
    forward_predecessors: HashMap<NodeIndex, NodeIndex>,
    reverse_predecessors: HashMap<NodeIndex, NodeIndex>,
    meet_from: NodeIndex,
    meet_to: NodeIndex,
}

impl DijkstraRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let batch_generator = PDBatchGenerator::new(&exploration_data);
        let graph = exploration_data.ref_graph.clone();

        DijkstraRouter {
            exploration_data,
            batch_generator,
            graph,
            forward_predecessors: HashMap::new(),
            reverse_predecessors: HashMap::new(),
            meet_from: NodeIndex::end(),
            meet_to: NodeIndex::end(),
        }
    }

    pub fn query_wp(&mut self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
        let s = self.exploration_data.waypoint_to_index[&start_wp] as usize;
        let t = self.exploration_data.waypoint_to_index[&goal_wp] as usize;
        let s = NodeIndex::new(s);
        let t = NodeIndex::new(t);
        let _ = self.bidirectional_dials(&self.graph.clone(), s, t, None)?;
        let p = self.rebuild_path(s, t);
        Some(self.exploration_data.index_to_waypoint_many(&p))
    }

    /// Reconstructs the shortest path from start_node to goal_node using the most recent
    /// predecessor maps and meeting points from a successful bidirectional Dijkstra search.
    pub fn rebuild_path(&self, start_node: NodeIndex, goal_node: NodeIndex) -> Vec<usize> {
        let nodeindex_path = self.rebuild_path_from(
            start_node,
            goal_node,
            &self.forward_predecessors,
            &self.reverse_predecessors,
            self.meet_from,
            self.meet_to,
        );

        nodeindex_path.iter().map(|ni| ni.index()).collect()
    }

    /// Reconstructs the shortest path from start_node to goal_node using the predecessor maps
    /// and meeting points from a successful bidirectional Dijkstra search.
    ///
    /// Returns the path as a Vec<usize> containing waypoint indices (via .index()),
    /// or an empty Vec if reconstruction fails (broken predecessor chain, invalid meeting points, etc.).
    ///
    /// # Panics
    /// Does not panic. Returns empty Vec on any failure condition instead.
    pub fn rebuild_path_from(
        &self,
        start_node: NodeIndex,
        goal_node: NodeIndex,
        forward_data: &HashMap<NodeIndex, NodeIndex>,
        reverse_data: &HashMap<NodeIndex, NodeIndex>,
        forward_meet: NodeIndex,
        reverse_meet: NodeIndex,
    ) -> Vec<NodeIndex> {
        // Early exit if meeting points look invalid
        if forward_meet == NodeIndex::end() || reverse_meet == NodeIndex::end() {
            return Vec::new();
        }

        // 1. Build forward segment: start → ... → forward_meet
        let mut forward_path = Vec::new();
        let mut current = forward_meet;

        while current != start_node {
            forward_path.push(current);
            match forward_data.get(&current) {
                Some(&prev) => current = prev,
                None => return Vec::new(), // Broken chain → no valid path
            }
        }
        forward_path.push(start_node);
        forward_path.reverse(); // now: start_node → ... → forward_meet

        // 2. Build backward segment: reverse_meet → ... → goal_node
        let mut backward_path = Vec::new();
        let mut current = reverse_meet;

        while current != goal_node {
            backward_path.push(current);
            match reverse_data.get(&current) {
                Some(&prev) => current = prev,
                None => return Vec::new(),
            }
        }
        backward_path.push(goal_node);

        // 3. Merge forward and backward segments
        let mut full_path = forward_path;
        if forward_meet != reverse_meet {
            full_path.push(reverse_meet);
        }

        full_path.extend(backward_path.into_iter().skip(1));
        full_path
    }

    /// Runs bidirectional Dijkstra and stores predecessors + connection points in self.
    /// Returns the shortest path weight if a path exists.
    pub fn bidirectional_dijkstra(
        &mut self,
        graph: &StableDiGraph<usize, usize>,
        start: NodeIndex,
        goal: NodeIndex,
        cutoff: Option<usize>,
    ) -> Option<usize> {
        self.forward_predecessors.clear();
        self.reverse_predecessors.clear();
        self.meet_from = NodeIndex::end();
        self.meet_to = NodeIndex::end();

        bidirectional_dijkstra(
            &graph,
            start,
            goal,
            &mut self.forward_predecessors,
            &mut self.reverse_predecessors,
            &mut self.meet_from,
            &mut self.meet_to,
            cutoff,
        )
    }

    /// Runs bidirectional Dijkstra and stores predecessors + connection points in self.
    /// Returns the shortest path weight if a path exists.
    pub fn bidirectional_dials(
        &mut self,
        graph: &StableDiGraph<usize, usize>,
        start: NodeIndex,
        goal: NodeIndex,
        cutoff: Option<usize>,
    ) -> Option<usize> {
        self.forward_predecessors.clear();
        self.reverse_predecessors.clear();
        self.meet_from = NodeIndex::end();
        self.meet_to = NodeIndex::end();

        bidirectional_dials(
            &graph,
            start,
            goal,
            &mut self.forward_predecessors,
            &mut self.reverse_predecessors,
            &mut self.meet_from,
            &mut self.meet_to,
            cutoff,
        )
    }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        // NOTE: Sorting pairs first by target then by source gives better approximations.
        let mut pairs = canonicalize_pairs(pairs);
        pairs.sort_by_key(|&(s, t)| (t, s));

        let neighbors = self.exploration_data.index_to_in_neighbors.clone();
        let mut graph = self.graph.clone();

        // // All terminals of all pairs are paid for in advance with zero-weight augmentation
        pairs.iter().for_each(|pair| {
            for v in [pair.0, pair.1] {
                for &n in neighbors[v].iter() {
                    graph.update_edge(NodeIndex::new(n), NodeIndex::new(v), 0);
                }
            }
        });

        let mut cutoffs_heap = self
            .exploration_data
            .generate_cutoff_heap(&pairs, Some(false));
        let mut used_pairs = FixedBitSet::with_capacity(pairs.len());

        let mut best_forward_predecessors = HashMap::new();
        let mut best_reverse_predecessors = HashMap::new();
        let mut best_meet_from = NodeIndex::end();
        let mut best_meet_to = NodeIndex::end();

        for batch in self.batch_generator.generate_pair_batches(&pairs, 50) {
            let mut active_pairs = batch
                .iter()
                .map(|(s, t)| (NodeIndex::new(*s), NodeIndex::new(*t)))
                .collect::<Vec<_>>();
            let mut use_cutoff = true;
            let expected_ones_count = batch.len() + used_pairs.count_ones(..);

            loop {
                let mut initial_cutoff = usize::MAX;
                if use_cutoff {
                    while let Some(Reverse((w, idx))) = cutoffs_heap.pop() {
                        if !used_pairs.contains(idx) {
                            initial_cutoff = w as usize;
                            cutoffs_heap.push(Reverse((w, idx)));
                            break;
                        }
                    }
                }

                let mut best_index = usize::MAX;
                let mut best_pair = None;
                let mut best_weight = initial_cutoff;

                for (i, &(s, t)) in active_pairs.iter().enumerate() {
                    // if let Some(w) = self.bidirectional_dials(&graph, s, t, Some(best_weight)) {
                    if let Some(w) = self.bidirectional_dijkstra(&graph, s, t, Some(best_weight)) {
                        if w < best_weight {
                            best_index = i;
                            best_pair = Some((s, t));
                            best_weight = w;

                            best_forward_predecessors.clone_from(&self.forward_predecessors);
                            best_reverse_predecessors.clone_from(&self.reverse_predecessors);
                            best_meet_from = self.meet_from;
                            best_meet_to = self.meet_to;
                        }

                        if w == 0 {
                            break;
                        }
                    }
                }

                if let Some(pair) = best_pair {
                    // println!("  found shortest path of weight: {}", best_weight);

                    active_pairs.swap_remove(best_index);
                    used_pairs.insert(best_index);
                    let orig_pair = (pair.0.index(), pair.1.index());
                    if let Some(original_idx) = pairs.iter().position(|&p| p == orig_pair) {
                        used_pairs.insert(original_idx);
                    }

                    let best_path = self.rebuild_path_from(
                        pair.0,
                        pair.1,
                        &best_forward_predecessors,
                        &best_reverse_predecessors,
                        best_meet_from,
                        best_meet_to,
                    );
                    ordered_removables.extend_from_slice(&best_path);

                    // Zero-weight augmentation.
                    for &v in &best_path {
                        let in_edges: Vec<EdgeIndex> = graph
                            .edges_directed(v, Direction::Incoming)
                            .map(|edge_ref| edge_ref.id())
                            .collect();
                        in_edges.iter().for_each(|&e| graph[e] = 0);
                    }
                } else {
                    let cutoff_failed = used_pairs.count_ones(..) != expected_ones_count;
                    if use_cutoff && cutoff_failed {
                        // println!("gssp: disabling cutoff...");
                        use_cutoff = false;
                        continue;
                    }
                    break;
                }
            }
        }

        let mut ordered_removables: Vec<_> = ordered_removables
            .iter()
            .map(|node_idx| node_idx.index())
            .collect();

        // Dedup + remove terminals.
        let mut seen = IntSet::from_iter(pairs.iter().flat_map(|&(s, t)| [s, t]));
        // let mut seen = IntSet::default();
        ordered_removables.retain(|&i| seen.insert(i));
        ordered_removables
    }
}

// MARK: - Bidirectional Dijkstra

pub fn bidirectional_dijkstra<G, K>(
    graph: &G,
    start: G::NodeId,
    goal: G::NodeId,
    forward_predecessors: &mut HashMap<G::NodeId, G::NodeId>,
    reverse_predecessors: &mut HashMap<G::NodeId, G::NodeId>,
    meet_from: &mut G::NodeId,
    meet_to: &mut G::NodeId,
    cutoff: Option<K>, // ← new parameter
) -> Option<K>
where
    G: Visitable + IntoEdgesDirected,
    G::NodeId: Eq + Hash + Copy,
    G::EdgeRef: EdgeRef<Weight = K>,
    K: Measure + Copy,
{
    let mut forward_visited = graph.visit_map();
    let mut forward_distance = HashMap::new();
    forward_distance.insert(start, K::default());

    let mut backward_visited = graph.visit_map();
    let mut backward_distance = HashMap::new();
    backward_distance.insert(goal, K::default());

    let mut forward_heap = BinaryHeap::new();
    let mut backward_heap = BinaryHeap::new();

    forward_heap.push(MinScored(K::default(), start));
    backward_heap.push(MinScored(K::default(), goal));

    let mut best_value: Option<K> = None;
    let mut best_connection: Option<(G::NodeId, G::NodeId)> = None;

    while !forward_heap.is_empty() && !backward_heap.is_empty() {
        let u = forward_heap.pop().unwrap().1;
        let v = backward_heap.pop().unwrap().1;

        // Early pruning: if current best + remaining optimistic distance already exceeds cutoff
        if let (Some(best), Some(cut)) = (best_value, cutoff) {
            if best >= cut {
                break;
            }
        }

        forward_visited.visit(u);
        backward_visited.visit(v);

        let distance_to_u = forward_distance[&u];
        let distance_to_v = backward_distance[&v];

        // Forward relaxation
        for edge in graph.edges_directed(u, Direction::Outgoing) {
            let x = edge.target();
            let current_edge_cost = *edge.weight();

            // Prune: don't explore this neighbor if path would exceed cutoff
            let optimistic_next = distance_to_u + current_edge_cost;
            if let Some(cut) = cutoff {
                if optimistic_next >= cut {
                    continue;
                }
            }

            if !forward_visited.is_visited(&x) {
                let next_score = optimistic_next;

                match forward_distance.entry(x) {
                    Occupied(mut entry) => {
                        if next_score < *entry.get() {
                            *entry.get_mut() = next_score;
                            forward_predecessors.insert(x, u);
                            forward_heap.push(MinScored(next_score, x));
                        }
                    }
                    Vacant(entry) => {
                        entry.insert(next_score);
                        forward_predecessors.insert(x, u);
                        forward_heap.push(MinScored(next_score, x));
                    }
                }
            }

            if backward_visited.is_visited(&x) {
                let potential = distance_to_u + current_edge_cost + backward_distance[&x];
                if let Some(cut) = cutoff {
                    if potential >= cut {
                        continue;
                    }
                }

                if best_value.map_or(true, |b| potential < b) {
                    best_value = Some(potential);
                    best_connection = Some((u, x));
                }
            }
        }

        // Backward relaxation – symmetric pruning
        for edge in graph.edges_directed(v, Direction::Incoming) {
            let x = edge.source();
            let current_edge_cost = *edge.weight();

            let optimistic_next = distance_to_v + current_edge_cost;
            if let Some(cut) = cutoff {
                if optimistic_next >= cut {
                    continue;
                }
            }

            if !backward_visited.is_visited(&x) {
                let next_score = optimistic_next;

                match backward_distance.entry(x) {
                    Occupied(mut entry) => {
                        if next_score < *entry.get() {
                            *entry.get_mut() = next_score;
                            reverse_predecessors.insert(x, v);
                            backward_heap.push(MinScored(next_score, x));
                        }
                    }
                    Vacant(entry) => {
                        entry.insert(next_score);
                        reverse_predecessors.insert(x, v);
                        backward_heap.push(MinScored(next_score, x));
                    }
                }
            }

            if forward_visited.is_visited(&x) {
                let potential = distance_to_v + current_edge_cost + forward_distance[&x];
                if let Some(cut) = cutoff {
                    if potential >= cut {
                        continue;
                    }
                }

                if best_value.map_or(true, |b| potential < b) {
                    best_value = Some(potential);
                    best_connection = Some((x, v));
                }
            }
        }

        // Early termination when current fronts are too far from best known
        if let Some(best) = best_value {
            if distance_to_u + distance_to_v >= best {
                let (from, to) = best_connection.unwrap();
                *meet_from = from;
                *meet_to = to;
                return Some(best);
            }
        }
    }

    best_value
}

pub fn bidirectional_dials<G>(
    graph: &G,
    start: G::NodeId,
    goal: G::NodeId,
    forward_predecessors: &mut HashMap<G::NodeId, G::NodeId>,
    reverse_predecessors: &mut HashMap<G::NodeId, G::NodeId>,
    meet_from: &mut G::NodeId,
    meet_to: &mut G::NodeId,
    cutoff: Option<usize>,
) -> Option<usize>
where
    G: Visitable + IntoEdgesDirected,
    G::NodeId: Eq + Hash + Copy,
    G::EdgeRef: EdgeRef<Weight = usize>,
{
    const MAX_WEIGHT: usize = 3;

    let mut forward_dist: HashMap<G::NodeId, usize> = HashMap::new();
    let mut reverse_dist: HashMap<G::NodeId, usize> = HashMap::new();

    forward_dist.insert(start, 0);
    reverse_dist.insert(goal, 0);

    let mut forward_buckets: [Vec<G::NodeId>; 4] = Default::default();
    let mut reverse_buckets: [Vec<G::NodeId>; 4] = Default::default();

    forward_buckets[0].push(start);
    reverse_buckets[0].push(goal);

    let mut best_distance = cutoff.unwrap_or(usize::MAX);
    let mut best_meet_node: Option<G::NodeId> = None;

    let mut forward_layer = 0usize;
    let mut reverse_layer = 0usize;
    let mut forward_bucket_index = 0usize;
    let mut reverse_bucket_index = 0usize;

    let mut have_forward = false;
    let mut have_reverse = false;

    loop {
        let mut made_progress = false;

        if forward_layer < best_distance {
            let next_forward_node = loop {
                if let Some(current_node) = forward_buckets[forward_bucket_index].pop() {
                    break Some(current_node);
                }
                forward_layer += 1;
                if forward_layer >= best_distance {
                    break None;
                }
                forward_bucket_index = (forward_bucket_index + 1) & MAX_WEIGHT;
            };

            if let Some(current_node) = next_forward_node {
                made_progress = true;
                have_forward = true;

                let current_distance = forward_dist[&current_node];

                for edge in graph.edges_directed(current_node, Direction::Outgoing) {
                    let neighbor = edge.target();
                    let weight = *edge.weight();
                    let new_distance = current_distance + weight;

                    if new_distance < *forward_dist.get(&neighbor).unwrap_or(&usize::MAX)
                        && new_distance < best_distance
                    {
                        forward_dist.insert(neighbor, new_distance);
                        forward_predecessors.insert(neighbor, current_node);
                        forward_buckets[new_distance & MAX_WEIGHT].push(neighbor);
                    }
                }

                if let Some(rev_dist) = reverse_dist.get(&current_node) {
                    let candidate = current_distance + *rev_dist;
                    if candidate < best_distance {
                        best_distance = candidate;
                        best_meet_node = Some(current_node);
                    }
                }
            }
        }

        if reverse_layer < best_distance {
            let next_reverse_node = loop {
                if let Some(current_node) = reverse_buckets[reverse_bucket_index].pop() {
                    break Some(current_node);
                }
                reverse_layer += 1;
                if reverse_layer >= best_distance {
                    break None;
                }
                reverse_bucket_index = (reverse_bucket_index + 1) & MAX_WEIGHT;
            };

            if let Some(current_node) = next_reverse_node {
                made_progress = true;
                have_reverse = true;

                let current_distance = reverse_dist[&current_node];

                for edge in graph.edges_directed(current_node, Direction::Incoming) {
                    let neighbor = edge.source();
                    let weight = *edge.weight();
                    let new_distance = current_distance + weight;

                    if new_distance < *reverse_dist.get(&neighbor).unwrap_or(&usize::MAX)
                        && new_distance < best_distance
                    {
                        reverse_dist.insert(neighbor, new_distance);
                        reverse_predecessors.insert(neighbor, current_node);
                        reverse_buckets[new_distance & MAX_WEIGHT].push(neighbor);
                    }
                }

                if let Some(fwd_dist_val) = forward_dist.get(&current_node) {
                    let candidate = current_distance + *fwd_dist_val;
                    if candidate < best_distance {
                        best_distance = candidate;
                        best_meet_node = Some(current_node);
                    }
                }
            }
        }

        if !made_progress {
            break;
        }

        if have_forward && have_reverse && forward_layer + reverse_layer >= best_distance {
            break;
        }
    }

    if let Some(m) = best_meet_node {
        *meet_from = m;
        *meet_to = m;
        Some(best_distance)
    } else {
        None
    }
}

// MARK: - Tests

#[cfg(test)]
mod tests {
    use super::*;
    use rand::{Rng, SeedableRng, rngs::StdRng};

    #[test]
    fn test_pair_shortest_paths() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DijkstraRouter::new(None);
        let idx_to_wp = router.exploration_data.index_to_waypoint.clone();
        let num_nodes = router.exploration_data.num_nodes;

        let mut rng = StdRng::seed_from_u64(9999);

        for _ in 0..100 {
            let s_idx = rng.random_range(0..num_nodes);
            let t_idx = rng.random_range(0..num_nodes);

            let s_wp = idx_to_wp[s_idx];
            let t_wp = idx_to_wp[t_idx];

            let router_path = router.query_wp(s_wp, t_wp);
            let dijkstra_path = ed.dijkstra_path(s_idx, t_idx, Some(false));

            match (router_path, dijkstra_path) {
                (Some(router_path), Some((_, dijkstra_path))) => {
                    let router_costs = ed.waypoint_to_weight_many(&router_path);
                    let router_cost: u32 = router_costs.iter().sum();

                    let dijkstra_wp_path = ed.index_to_waypoint_many(&dijkstra_path);
                    let dijkstra_costs = ed.waypoint_to_weight_many(&dijkstra_wp_path);
                    let dijkstra_cost: u32 = dijkstra_costs.iter().sum();

                    if router_cost != dijkstra_cost {
                        println!("--- COST MISMATCH {} → {} ---", s_wp, t_wp);

                        println!("Router path: {:?}", router_path);
                        println!("Router per-node costs: {:?}", router_costs);
                        println!("Router total cost: {}", router_cost);

                        println!("Dijkstra path: {:?}", dijkstra_wp_path);
                        println!("Dijkstra per-node costs: {:?}", dijkstra_costs);
                        println!("Dijkstra total cost: {}", dijkstra_cost);
                    }

                    assert_eq!(
                        router_cost, dijkstra_cost,
                        "Cost mismatch for {} → {}",
                        s_wp, t_wp
                    );
                }
                (None, None) => unreachable!("Neither found a path for {} → {}", s_wp, t_wp),
                (Some(_), None) => unreachable!(
                    "Router found path, Dijkstra did not for {} → {}",
                    s_wp, t_wp
                ),
                (None, Some(_)) => unreachable!(
                    "Dijkstra found path, Router did not for {} → {}",
                    s_wp, t_wp
                ),
            }
        }
    }

    #[test]
    fn test_pairs_are_connected() {
        let ed = ExplorationData::load_from_json(None);

        let mut test_router = DijkstraRouter::new(None);

        let wp_pairs_vec = test_router
            .exploration_data
            .generate_wp_pairs_seeded(50, false, None);
        let idx_pairs_vec: Vec<(usize, usize)> = wp_pairs_vec
            .iter()
            .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
            .collect();

        let test_result_idx = test_router.greedy_shortest_shared_paths(&idx_pairs_vec);

        if !ed.all_have_paths(&test_result_idx, &idx_pairs_vec) {
            let test_cost: u32 = ed.index_to_weight_many(&test_result_idx).iter().sum();
            let test_result_wp = ed.index_to_waypoint_many(&test_result_idx);

            println!("*** test pair waypoints: {:?}", wp_pairs_vec);
            println!(
                "visited {} waypoints with a cost of {}: {:?}",
                test_result_idx.len(),
                test_cost,
                test_result_wp
            );
            assert!(false);
        }
    }

    #[test]
    fn test_basic_greedy_shortest_shared_paths_correctness() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DijkstraRouter::new(None);

        let test_pairs: Vec<(usize, usize)> =
            vec![(144, 26), (131, 1), (1688, 601), (1683, 302), (952, 301)];
        let idx_pairs: Vec<(usize, usize)> = test_pairs
            .iter()
            .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
            .collect();

        let ordered_removables = router.greedy_shortest_shared_paths(&idx_pairs);

        let ordered_removables_wp = ed.index_to_waypoint_many(&ordered_removables);
        let mut costs = ed.waypoint_to_weight_many(&ordered_removables_wp);
        for (s, t) in test_pairs {
            let s_idx = ed.waypoint_to_index[&s];
            let t_idx = ed.waypoint_to_index[&t];
            costs.push(ed.index_to_weight[s_idx]);
            costs.push(ed.index_to_weight[t_idx]);
        }
        let total_cost: u32 = costs.iter().sum();

        assert_eq!(
            total_cost, 47,
            "Total exploration cost after shared-path optimization did not match expected value"
        );
    }
}
