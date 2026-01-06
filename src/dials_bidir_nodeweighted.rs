// dials_nw_bidir_pd.rs

// NOTE: This files active version of the Dial's algorithm is based on the undirected node weighted
// exploration planar graph.

/// Implementation of the Dial's algorithm.
///
/// Static reference graph details:
/// * Node weighted planar graph node weights in range 0..=3
/// * 947 nodes and 2149 edges
/// * 472 leaf nodes; 386 degree 2 to 4 nodes; 89 >= 5 degree nodes
/// * Undirected edges with no weight.
///
/// Key components:
/// * Bi-directional Dial's algorithm
/// * Batching via Primal-Dual algorithm
/// * Contraction Hierarchy cutoff generation
use std::cmp::Reverse;
use std::collections::BinaryHeap;

use super::common::{ExplorationData, PDBatchGenerator};
use nohash_hasher::IntSet;
use smallvec::SmallVec;

pub struct DialsBiDirNodeWeightedRouter {
    exploration_data: ExplorationData,

    // PD generator
    batch_generator: PDBatchGenerator,

    // BiDir
    forward_distance: Vec<usize>,
    reverse_distance: Vec<usize>,
    forward_predecessors: Vec<usize>,
    reverse_predecessors: Vec<usize>,
    forward_buckets: [SmallVec<[usize; 32]>; 4],
    reverse_buckets: [SmallVec<[usize; 32]>; 4],
}

impl DialsBiDirNodeWeightedRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let batch_generator = PDBatchGenerator::new(&exploration_data);
        let num_nodes = exploration_data.num_nodes.clone();

        Self {
            exploration_data,
            batch_generator,
            forward_distance: vec![usize::MAX; num_nodes],
            reverse_distance: vec![usize::MAX; num_nodes],
            forward_predecessors: vec![usize::MAX; num_nodes],
            reverse_predecessors: vec![usize::MAX; num_nodes],
            forward_buckets: Default::default(),
            reverse_buckets: Default::default(),
        }
    }

    pub fn dials_bidir_node_weighted(
        &mut self,
        neighbors: &[SmallVec<[usize; 4]>],
        weights: &Vec<usize>,
        start: usize,
        goal: usize,
        cutoff: usize,
    ) -> Option<(usize, usize)> {
        const MAX_WEIGHT: usize = 3; // assumes node_weight[i] in [0..=3]

        let n = neighbors.len();
        if start >= n || goal >= n {
            return None;
        }
        if start == goal {
            return Some((0, start));
        }

        // SAFETY: Special-case handling for super-root...
        // When using the node weighted approach with a goal of super-root, we
        // need to ensure that the can not have 'shortcuts' between other nodes.
        // This is done by forcing the meet node to be the super-root on the reverse
        // path, and ensuring the super root is not entered as a neighbor on the
        // forward path, which forces the forward path to expand to the super root.
        let super_root_index = self.exploration_data.waypoint_to_index[&99999];
        let goal_is_super_root = goal == super_root_index;

        self.forward_distance.fill(usize::MAX);
        self.reverse_distance.fill(usize::MAX);
        self.forward_predecessors.fill(usize::MAX);
        self.reverse_predecessors.fill(usize::MAX);

        for bucket in &mut self.forward_buckets {
            bucket.clear();
        }
        for bucket in &mut self.reverse_buckets {
            bucket.clear();
        }

        self.forward_distance[start] = 0;
        self.reverse_distance[goal] = 0;

        self.forward_buckets[0].push(start);
        self.reverse_buckets[0].push(goal);

        let mut forward_layer: usize = 0;
        let mut reverse_layer: usize = 0;

        let mut forward_bucket_index: usize = 0;
        let mut reverse_backet_index: usize = 0;

        let mut best_distance = cutoff;
        let mut best_meet_node: Option<usize> = None;

        loop {
            let mut made_progress = false;

            if forward_layer < best_distance {
                let next_forward_node = loop {
                    if let Some(node) = self.forward_buckets[forward_bucket_index].pop() {
                        break Some(node);
                    }
                    forward_layer += 1;
                    if forward_layer >= best_distance {
                        break None;
                    }
                    forward_bucket_index = (forward_bucket_index + 1) & MAX_WEIGHT;
                };

                if let Some(current_node) = next_forward_node {
                    made_progress = true;
                    let current_distance = self.forward_distance[current_node];

                    // forward side can only help if reverse side can still contribute
                    let forward_cap = best_distance.saturating_sub(reverse_layer);

                    for &neighbor in &neighbors[current_node] {
                        // NOTE: Special-case handling for super-root
                        if neighbor == super_root_index && !goal_is_super_root {
                            continue;
                        }

                        let new_distance = current_distance + weights[neighbor];

                        if new_distance < self.forward_distance[neighbor]
                            && new_distance < forward_cap
                        {
                            self.forward_distance[neighbor] = new_distance;
                            self.forward_predecessors[neighbor] = current_node;
                            self.forward_buckets[new_distance & MAX_WEIGHT].push(neighbor);
                        }
                    }

                    if self.reverse_distance[current_node] != usize::MAX {
                        let candidate = current_distance + self.reverse_distance[current_node];
                        if candidate < best_distance {
                            best_distance = candidate;
                            best_meet_node = Some(current_node);
                        }
                    }
                }
            }

            // NOTE: Special-case handling for super-root (force forward path only to super-root)
            if !goal_is_super_root && reverse_layer < best_distance {
                let next_reverse_node = loop {
                    if let Some(node) = self.reverse_buckets[reverse_backet_index].pop() {
                        break Some(node);
                    }
                    reverse_layer += 1;
                    if reverse_layer >= best_distance {
                        break None;
                    }
                    reverse_backet_index = (reverse_backet_index + 1) & MAX_WEIGHT;
                };

                if let Some(current_node) = next_reverse_node {
                    made_progress = true;
                    let current_distance = self.reverse_distance[current_node];

                    // reverse side can only help if forward side can still contribute
                    let reverse_cap = best_distance.saturating_sub(forward_layer);

                    for &neighbor in &neighbors[current_node] {
                        let new_distance = current_distance + weights[current_node];

                        if new_distance < self.reverse_distance[neighbor]
                            && new_distance < reverse_cap
                        {
                            self.reverse_distance[neighbor] = new_distance;
                            self.reverse_predecessors[neighbor] = current_node;
                            self.reverse_buckets[new_distance & MAX_WEIGHT].push(neighbor);
                        }
                    }

                    if self.forward_distance[current_node] != usize::MAX {
                        let candidate = current_distance + self.forward_distance[current_node];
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

            if best_meet_node.is_some() && (forward_layer + reverse_layer >= best_distance) {
                break;
            }
        }

        best_meet_node.map(|m| (best_distance, m))
    }

    pub fn rebuild_path(&self, start: usize, goal: usize, meet: usize) -> Vec<usize> {
        let mut left = Vec::new();
        let mut right = Vec::new();

        // forward: meet -> start
        let mut u = meet;
        while u != start && self.forward_predecessors[u] != usize::MAX {
            left.push(u);
            u = self.forward_predecessors[u] as usize;
        }
        left.push(start);
        left.reverse();

        // backward: meet -> goal
        let mut u = meet;
        while u != goal && self.reverse_predecessors[u] != usize::MAX {
            u = self.reverse_predecessors[u] as usize;
            right.push(u);
        }

        left.into_iter().chain(right.into_iter()).collect()
    }

    pub fn rebuild_path_from(
        &self,
        start: usize,
        goal: usize,
        meet: usize,
        pred_f: &[usize],
        pred_b: &[usize],
    ) -> Vec<usize> {
        let mut left = Vec::new();
        let mut right = Vec::new();

        // forward: meet -> start
        let mut u = meet;
        while u != start && pred_f[u] != usize::MAX {
            left.push(u);
            u = pred_f[u];
        }
        left.push(start);
        left.reverse();

        // backward: meet -> goal
        let mut u = meet;
        while u != goal && pred_b[u] != usize::MAX {
            u = pred_b[u];
            right.push(u);
        }

        left.into_iter().chain(right.into_iter()).collect()
    }

    pub fn query_wp(&mut self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
        let start_idx = *self.exploration_data.waypoint_to_index.get(&start_wp)?;
        let goal_idx = *self.exploration_data.waypoint_to_index.get(&goal_wp)?;

        let neighbors = self.exploration_data.index_to_neighbors.clone();
        let node_weight = self.exploration_data.index_to_weight.clone();
        let weights = node_weight.into_iter().map(|(_, w)| w).collect::<Vec<_>>();

        let cutoff = usize::MAX;

        if let Some((_, meet)) =
            self.dials_bidir_node_weighted(&neighbors, &weights, start_idx, goal_idx, cutoff)
        {
            let path_indices = self.rebuild_path(start_idx, goal_idx, meet);
            Some(self.exploration_data.index_to_waypoint_many(&path_indices))
        } else {
            None
        }
    }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        if pairs.is_empty() {
            return Vec::new();
        }

        let super_root_index = self.exploration_data.waypoint_to_index[&99999];
        let mut neighbors = self.exploration_data.index_to_neighbors.clone();
        for (i, n) in neighbors.iter_mut().enumerate() {
            if self.exploration_data.nodes[i].is_base_town {
                n.push(super_root_index);
            }
        }
        let mut weights = self
            .exploration_data
            .index_to_weight
            .iter()
            .map(|(_, w)| *w)
            .collect::<Vec<_>>();

        // priority queue of FastPaths cutoffs
        let mut cutoffs_heap = BinaryHeap::new();
        for (i, &(s, t)) in pairs.iter().enumerate() {
            let fp_weight = self.exploration_data.query_idx_distance(s, t);
            cutoffs_heap.push(Reverse((fp_weight, i)));
        }

        let pair_batches = if pairs.len() <= 50 {
            vec![
                pairs
                    .iter()
                    .cloned()
                    .collect::<SmallVec<[(usize, usize); 4]>>(),
            ]
        } else {
            self.batch_generator.primal_dual_batch_generator(pairs)
        };

        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);
        let mut used_pairs = vec![false; pairs.len()];

        for batch in pair_batches {
            let mut active_pairs = batch.to_vec();

            loop {
                let mut best_index = usize::MAX;
                let mut best_pair = None;

                let mut initial_cutoff = usize::MAX;
                let mut heap_entry_found = false;

                while let Some(Reverse((w, idx))) = cutoffs_heap.pop() {
                    if !used_pairs[idx] {
                        initial_cutoff = w;
                        cutoffs_heap.push(Reverse((w, idx)));
                        heap_entry_found = true;
                        break;
                    }
                }

                if !heap_entry_found && active_pairs.is_empty() {
                    break;
                }

                let mut best_weight = initial_cutoff;
                let mut best_original_pair_idx = usize::MAX;

                let mut best_meet = usize::MAX;
                let mut best_pred_f = vec![usize::MAX; self.forward_predecessors.len()];
                let mut best_pred_b = vec![usize::MAX; self.reverse_predecessors.len()];

                for (i, &(s, t)) in active_pairs.iter().enumerate() {
                    if let Some((w, meet)) =
                        self.dials_bidir_node_weighted(&neighbors, &weights, s, t, best_weight)
                    {
                        best_index = i;
                        best_pair = Some((s, t));
                        best_weight = w;
                        best_meet = meet;

                        best_pred_f.copy_from_slice(&self.forward_predecessors);
                        best_pred_b.copy_from_slice(&self.reverse_predecessors);

                        if let Some(original_idx) = pairs.iter().position(|&p| p == (s, t)) {
                            best_original_pair_idx = original_idx;
                        }
                    }
                }

                if let Some(pair) = best_pair {
                    active_pairs.swap_remove(best_index);

                    if best_original_pair_idx != usize::MAX {
                        used_pairs[best_original_pair_idx] = true;
                    }

                    let path = {
                        self.rebuild_path_from(
                            pair.0,
                            pair.1,
                            best_meet,
                            &best_pred_f,
                            &best_pred_b,
                        )
                    };

                    ordered_removables.extend(&path);

                    for u in path {
                        weights[u] = 0;
                    }
                } else {
                    break;
                }
            }
        }

        let mut seen = IntSet::from_iter(pairs.iter().flat_map(|&(s, t)| [s, t]));
        // let mut seen = RapidHashSet::default();
        ordered_removables.retain(|&i| seen.insert(i));
        ordered_removables
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_pair_shortest_paths() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DialsBiDirNodeWeightedRouter::new(None);

        let mut passed_test = true;
        let mut tests_processed = 0;
        let mut total_failures = 0;
        let mut gap_greater_than_1_count = 0;

        let num_tests = 2_000;
        let pairs = ed.generate_pairs(num_tests, false, Some(5));
        for (i, &(s_wp, t_wp)) in pairs.iter().enumerate() {
            let s_idx = ed.waypoint_to_index[&s_wp];
            let t_idx = ed.waypoint_to_index[&t_wp];

            // println!("Test [#{}] {} → {}", i, s_wp, t_wp);
            // Test isolatation
            // if i != 1900 {
            //     continue;
            // }
            tests_processed += 1;

            let router_path = router.query_wp(s_wp, t_wp);
            let dijkstra_path = ed.dijkstra_path(s_idx, t_idx);

            match (router_path, dijkstra_path) {
                (Some(router_path), Some((_, dijkstra_path))) => {
                    let router_costs = ed.waypoint_to_weight_many(&router_path);
                    let router_cost: usize = router_costs.iter().sum();

                    let dijkstra_wp_path = ed.index_to_waypoint_many(&dijkstra_path);
                    let dijkstra_costs = ed.waypoint_to_weight_many(&dijkstra_wp_path);
                    let dijkstra_cost: usize = dijkstra_costs.iter().sum();

                    if router_cost != dijkstra_cost {
                        println!("\n[test pair #: {i}] Testing {} → {}", s_wp, t_wp);
                        println!("--- COST MISMATCH {} → {} ---", s_wp, t_wp);

                        println!("Router path: {:?}", router_path);
                        println!("Router per-node costs: {:?}", router_costs);
                        println!("Router total cost: {}", router_cost);

                        println!("Dijkstra path: {:?}", dijkstra_wp_path);
                        println!("Dijkstra per-node costs: {:?}", dijkstra_costs);
                        println!("Dijkstra total cost: {}", dijkstra_cost);
                    }

                    let gap = router_cost.abs_diff(dijkstra_cost);
                    passed_test &= gap == 0;
                    if gap != 0 {
                        println!(
                            "Cost mismatch for {} → {} (actual: {}, expected: {})",
                            s_wp, t_wp, router_cost, dijkstra_cost
                        );
                        total_failures += 1;
                        if gap > 1 {
                            gap_greater_than_1_count += 1;
                        }
                    }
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

        println!("total failures: {} of {}", total_failures, tests_processed);
        println!("gap greater than 1 count: {}", gap_greater_than_1_count);
        assert!(passed_test);
    }

    #[test]
    fn test_pairs_are_connected() {
        let ed = ExplorationData::load_from_json(None);

        let mut test_router = DialsBiDirNodeWeightedRouter::new(None);

        let wp_pairs_vec = test_router.exploration_data.generate_pairs(50, false, None);
        let idx_pairs_vec: Vec<(usize, usize)> = wp_pairs_vec
            .iter()
            .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
            .collect();

        let test_result_idx = test_router.greedy_shortest_shared_paths(&idx_pairs_vec);

        if !ed.all_have_paths(&test_result_idx, &idx_pairs_vec) {
            let test_cost = ed
                .index_to_weight_many(&test_result_idx)
                .iter()
                .sum::<usize>();
            let test_result_wp = ed.index_to_waypoint_many(&test_result_idx);

            println!("*** test pair waypoints: {:?}", wp_pairs_vec);
            println!(
                "visited {} waypoints with a cost of {}: {:?}",
                test_result_idx.len(),
                test_cost,
                test_result_wp
            );
            ed.all_have_paths(&test_result_idx, &idx_pairs_vec);

            // test_router.greedy_shortest_shared_paths_dbg(&idx_pairs_vec);
            assert!(false);
        }
    }

    #[test]
    fn test_basic_greedy_shortest_shared_paths_correctness() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DialsBiDirNodeWeightedRouter::new(None);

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
            costs.push(ed.index_to_weight[&s_idx]);
            costs.push(ed.index_to_weight[&t_idx]);
        }
        let total_cost: usize = costs.iter().sum();

        assert_eq!(
            total_cost, 47,
            "Total exploration cost after shared-path optimization did not match expected value (47)"
        );
    }

    #[test]
    fn test_basic_greedy_shortest_shared_paths_correctness_directed() {
        let ed = ExplorationData::load_from_json(None);

        // Test basetown waypoints
        let test_pairs = [(48, 99999), (1136, 653), (1621, 1623)];
        let test_wps: Vec<usize> = test_pairs
            .iter()
            .flat_map(|&(from, to)| vec![from, to])
            .collect();
        println!("test_pairs: {test_wps:?}");
        let test_pairs_costs = ed.waypoint_to_weight_many(&test_wps);
        println!("test_pairs_costs: {test_pairs_costs:?}");

        let idx_pairs: Vec<(usize, usize)> = test_pairs
            .iter()
            .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
            .collect();

        let mut router = DialsBiDirNodeWeightedRouter::new(None);

        let ordered_removables = router.greedy_shortest_shared_paths(&idx_pairs);

        let ordered_removables_wp = ed.index_to_waypoint_many(&ordered_removables);
        println!("ordered_removables_wp: {ordered_removables_wp:?}");

        let mut costs = ed.waypoint_to_weight_many(&ordered_removables_wp);
        for (s, t) in test_pairs {
            let s_idx = ed.waypoint_to_index[&s];
            let t_idx = ed.waypoint_to_index[&t];
            costs.push(ed.index_to_weight[&s_idx]);
            costs.push(ed.index_to_weight[&t_idx]);
        }
        println!("costs: {costs:?}");
        let total_cost: usize = costs.iter().sum();

        assert_eq!(
            total_cost, 17,
            "Total exploration cost after shared-path optimization did not match expected value"
        );
    }

    #[test]
    fn test_super_root_meet_behavior() {
        let ed = ExplorationData::load_from_json(None);

        // Test basetown waypoints
        let test_pairs = [(21, 99999), (303, 99999), (21, 303)];
        let test_wps: Vec<usize> = test_pairs
            .iter()
            .flat_map(|&(from, to)| vec![from, to])
            .collect();
        println!("test_pairs: {test_wps:?}");
        let test_pairs_costs = ed.waypoint_to_weight_many(&test_wps);
        println!("test_pairs_costs: {test_pairs_costs:?}");

        let idx_pairs: Vec<(usize, usize)> = test_pairs
            .iter()
            .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
            .collect();

        let mut router = DialsBiDirNodeWeightedRouter::new(None);

        let ordered_removables = router.greedy_shortest_shared_paths(&idx_pairs);

        let ordered_removables_wp = ed.index_to_waypoint_many(&ordered_removables);
        println!("ordered_removables_wp: {ordered_removables_wp:?}");

        let mut costs = ed.waypoint_to_weight_many(&ordered_removables_wp);
        println!("pre terminal addition costs: {costs:?}");
        let mut seen_terminals = IntSet::default();
        for (s, t) in test_pairs {
            let s_idx = ed.waypoint_to_index[&s];
            let t_idx = ed.waypoint_to_index[&t];
            if !seen_terminals.contains(&s_idx) {
                costs.push(ed.index_to_weight[&s_idx]);
                seen_terminals.insert(s_idx);
            }
            if !seen_terminals.contains(&t_idx) {
                costs.push(ed.index_to_weight[&t_idx]);
                seen_terminals.insert(t_idx);
            }
        }
        println!("post terminal addition costs: {costs:?}");
        let total_cost: usize = costs.iter().sum();

        if total_cost != 6 {
            let res_1 = router.query_wp(test_pairs[0].0, test_pairs[0].1).unwrap();
            let res_1_costs = ed.waypoint_to_weight_many(&res_1);
            let res_2 = router.query_wp(test_pairs[1].0, test_pairs[1].1).unwrap();
            let res_2_costs = ed.waypoint_to_weight_many(&res_2);
            let res_3 = router.query_wp(test_pairs[2].0, test_pairs[2].1).unwrap();
            let res_3_costs = ed.waypoint_to_weight_many(&res_3);
            println!("query_wp result_1: {res_1:?} costs: {res_1_costs:?}");
            println!("query_wp result_2: {res_2:?} costs: {res_2_costs:?}");
            println!("query_wp result_3: {res_3:?} costs: {res_3_costs:?}");
        }

        assert_eq!(
            total_cost, 6,
            "Total exploration cost after shared-path optimization did not match expected value (6)"
        );
    }
}
