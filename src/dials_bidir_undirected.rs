// dials_bidir.rs

// NOTE: This files active version of the Dial's algorithm as of the commit
// is setup as _undirected_ so when implementing the bidirectional Dial's
// to work in a directed sense the commented out bidir path function will likely
// need to be used if SUPER_ROOT is present... this is a TODO

/// Implementation of Bi-directional Dial's algorithm.
///
/// Static reference graph details:
/// * Node weighted planar graph node weights in range 0..=3
/// * 947 nodes and 2149 edges
/// * 472 leaf nodes; 386 degree 2 to 4 nodes; 89 >= 5 degree nodes
/// * Bi-directional anti-parallel edges with head node weight as edge weight
///
/// Key components:
/// * Bi-directional Dial's algorithm
/// * Batching via Primal-Dual algorithm
/// * Contraction Hierarchy cutoff generation
///
use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::common::{PDBatchGenerator, canonicalize_pairs};

use super::common::ExplorationData;
use fixedbitset::FixedBitSet;
use nohash_hasher::IntSet;
use rapidhash::RapidHashMap;
use smallvec::SmallVec;

pub struct DialsBiDirUndirectedRouter {
    pub exploration_data: ExplorationData,

    tail_adj_pos: RapidHashMap<(usize, usize), usize>,
    rev_tail_adj_pos: RapidHashMap<(usize, usize), usize>,

    // PD generator
    batch_generator: PDBatchGenerator,

    // Dial's BiDir
    forward_data: Vec<(u32, u32)>, // (distance, predecessor)
    reverse_data: Vec<(u32, u32)>,
    forward_buckets: [Vec<usize>; 4],
    reverse_buckets: [Vec<usize>; 4],
    dials_touched_indices: FixedBitSet,
}

impl DialsBiDirUndirectedRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let tail_adj_pos = exploration_data.arc_key_tail_adj_index.clone();
        let rev_tail_adj_pos = exploration_data.rev_arc_key_tail_adj_index.clone();

        let batch_generator = PDBatchGenerator::new(&exploration_data);
        let num_nodes = exploration_data.num_nodes;

        DialsBiDirUndirectedRouter {
            exploration_data,
            tail_adj_pos,
            rev_tail_adj_pos,
            batch_generator,
            forward_data: vec![(u32::MAX, u32::MAX); num_nodes],
            reverse_data: vec![(u32::MAX, u32::MAX); num_nodes],
            forward_buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
            reverse_buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
            dials_touched_indices: FixedBitSet::with_capacity(num_nodes),
        }
    }

    pub fn generate_cutoff_heap(
        &mut self,
        pairs: &[(usize, usize)],
    ) -> BinaryHeap<Reverse<(usize, usize)>> {
        let mut cutoffs_heap = BinaryHeap::new();
        for (i, &(s, t)) in pairs.iter().enumerate() {
            let fp_weight = self.exploration_data.query_idx_distance(s, t);
            cutoffs_heap.push(Reverse((fp_weight, i)));
        }

        cutoffs_heap
    }

    /// When pairs.len is less than batching threshold no batching is done
    pub fn generate_pair_batches(
        &mut self,
        pairs: &[(usize, usize)],
        batching_threshold: usize,
    ) -> Vec<SmallVec<[(usize, usize); 4]>> {
        if pairs.len() <= batching_threshold {
            vec![
                pairs
                    .iter()
                    .cloned()
                    .collect::<SmallVec<[(usize, usize); 4]>>(),
            ]
        } else {
            self.batch_generator.primal_dual_batch_generator(pairs)
        }
    }

    pub fn query_wp(&mut self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
        let start_idx = *self.exploration_data.waypoint_to_index.get(&start_wp)?;
        let goal_idx = *self.exploration_data.waypoint_to_index.get(&goal_wp)?;

        let cutoff = self.exploration_data.num_nodes as u32;
        let adj = self.exploration_data.index_to_weighted_neighbors.clone();

        // ------------------------------------------------------------
        // Build reverse adjacency (same weights as forward edges)
        // ------------------------------------------------------------
        let mut rev = vec![SmallVec::<[(usize, usize); 4]>::new(); adj.len()];
        for u in 0..adj.len() {
            for &(v, w) in &adj[u] {
                rev[v].push((u, w));
            }
        }

        // Run BiDir Dials
        if let Some((_, meet)) = self.dials_path_bidir(&adj, &rev, start_idx, goal_idx, cutoff) {
            // Rebuild the bidirectional path
            let path_indices = self.rebuild_path_bidir(start_idx, goal_idx, meet);
            Some(self.exploration_data.index_to_waypoint_many(&path_indices))
        } else {
            None
        }
    }

    pub fn rebuild_path_bidir(&self, start: usize, goal: usize, meet: usize) -> Vec<usize> {
        let mut left = Vec::new();
        let mut cur = meet;

        while cur != start {
            left.push(cur);
            let p = self.forward_data[cur].1;
            if p == u32::MAX {
                return Vec::new();
            }
            cur = p as usize;
        }
        left.push(start);
        left.reverse();

        let mut right = Vec::new();
        cur = meet;
        while cur != goal {
            let p = self.reverse_data[cur].1;
            if p == u32::MAX {
                return Vec::new();
            }
            cur = p as usize;
            right.push(cur);
        }

        left.into_iter().chain(right.into_iter()).collect()
    }

    pub fn rebuild_path_bidir_from(
        &self,
        start: usize,
        goal: usize,
        meet: usize,
        forward_data: &[(u32, u32)],
        reverse_data: &[(u32, u32)],
    ) -> Vec<usize> {
        // ----- FORWARD HALF -----
        let mut left = Vec::new();
        let mut cur = meet;

        while cur != start {
            left.push(cur);
            let p = forward_data[cur].1;
            if p == u32::MAX {
                return Vec::new();
            }
            cur = p as usize;
        }
        left.push(start);
        left.reverse();

        // ----- BACKWARD HALF -----
        let mut right = Vec::new();
        cur = meet;

        while cur != goal {
            let p = reverse_data[cur].1;
            if p == u32::MAX {
                return Vec::new();
            }
            cur = p as usize;
            right.push(cur);
        }

        left.into_iter().chain(right.into_iter()).collect()
    }

    pub fn dials_path_bidir(
        &mut self,
        forward_adjacency: &[SmallVec<[(usize, usize); 4]>],
        reverse_adjacency: &[SmallVec<[(usize, usize); 4]>],
        start_node: usize,
        goal_node: usize,
        cutoff: u32,
    ) -> Option<(u32, usize)> {
        const MAX_WEIGHT: usize = 3;

        let n = forward_adjacency.len();
        if start_node >= n || goal_node >= n {
            return None;
        }
        if start_node == goal_node {
            return Some((0, start_node));
        }

        for idx in self.dials_touched_indices.ones() {
            self.forward_data[idx] = (u32::MAX, u32::MAX); // (distance, predecessor)
            self.reverse_data[idx] = (u32::MAX, u32::MAX);
        }
        for bucket in &mut self.forward_buckets {
            bucket.clear();
        }
        for bucket in &mut self.reverse_buckets {
            bucket.clear();
        }
        self.dials_touched_indices.clear();

        self.forward_data[start_node] = (0, u32::MAX);
        self.reverse_data[goal_node] = (0, u32::MAX);

        self.forward_buckets[0].push(start_node);
        self.reverse_buckets[0].push(goal_node);

        self.dials_touched_indices.insert(start_node);
        self.dials_touched_indices.insert(goal_node);

        let mut forward_layer: u32 = 0;
        let mut reverse_layer: u32 = 0;
        let mut forward_bucket_index: usize = 0;
        let mut reverse_bucket_index: usize = 0;

        let mut best_distance = cutoff;
        let mut best_meet_node: Option<usize> = None;

        let mut have_forward = false;
        let mut have_reverse = false;

        loop {
            let mut made_progress = false;

            if forward_layer < best_distance {
                let next_forward_node = loop {
                    if let Some(current_node) = self.forward_buckets[forward_bucket_index].pop() {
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

                    let current_distance = self.forward_data[current_node].0;

                    for &(neighbor, weight) in &forward_adjacency[current_node] {
                        let new_distance = current_distance + weight as u32;
                        if new_distance < self.forward_data[neighbor].0 && new_distance < cutoff {
                            self.dials_touched_indices.insert(neighbor);
                            self.forward_data[neighbor] = (new_distance, current_node as u32);
                            self.forward_buckets[(new_distance as usize) & MAX_WEIGHT]
                                .push(neighbor);
                        }
                    }

                    if self.reverse_data[current_node].0 != u32::MAX {
                        let candidate = current_distance + self.reverse_data[current_node].0;
                        if candidate < best_distance {
                            best_distance = candidate;
                            best_meet_node = Some(current_node);
                        }
                    }
                }
            }

            if reverse_layer < best_distance {
                let next_reverse_node = loop {
                    if let Some(node) = self.reverse_buckets[reverse_bucket_index].pop() {
                        break Some(node);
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

                    let current_distance = self.reverse_data[current_node].0;

                    for &(neighbor, weight) in &reverse_adjacency[current_node] {
                        let new_distance = current_distance + weight as u32;
                        if new_distance < self.reverse_data[neighbor].0 && new_distance < cutoff {
                            self.dials_touched_indices.insert(neighbor);
                            self.reverse_data[neighbor] = (new_distance, current_node as u32);
                            self.reverse_buckets[(new_distance as usize) & MAX_WEIGHT]
                                .push(neighbor);
                        }
                    }

                    if self.forward_data[current_node].0 != u32::MAX {
                        let candidate = current_distance + self.forward_data[current_node].0;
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

            // if best_meet_node.is_some() && (forward_layer + reverse_layer >= best_distance) {
            if have_forward && have_reverse && (forward_layer + reverse_layer >= best_distance) {
                break;
            }
        }

        best_meet_node.map(|m| (best_distance, m))
    }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        // NOTE: Sorting pairs first by target then by source gives better approximations.
        let mut pairs = canonicalize_pairs(pairs);
        pairs.sort_by_key(|&(s, t)| (t, s));

        let neighbors = self.exploration_data.index_to_neighbors.clone();
        let mut forward_neighbors = self.exploration_data.index_to_weighted_neighbors.clone();
        let mut reverse_neighbors = self
            .exploration_data
            .rev_index_to_weighted_neighbors
            .clone();
        let mut cutoffs_heap = self.generate_cutoff_heap(&pairs);
        let mut used_pairs = FixedBitSet::with_capacity(pairs.len());

        let mut best_forward_data = vec![(u32::MAX, u32::MAX); self.forward_data.len()];
        let mut best_reverse_data = vec![(u32::MAX, u32::MAX); self.reverse_data.len()];
        let mut best_meet: usize = usize::MAX;

        for batch in self.generate_pair_batches(&pairs, 50) {
            let mut active_pairs = batch.to_vec();

            loop {
                let mut initial_cutoff = u32::MAX;
                while let Some(Reverse((w, idx))) = cutoffs_heap.pop() {
                    if !used_pairs.contains(idx) {
                        initial_cutoff = w as u32;
                        cutoffs_heap.push(Reverse((w, idx)));
                        break;
                    }
                }

                let mut best_index = usize::MAX;
                let mut best_pair = None;
                let mut best_weight = initial_cutoff;

                for (i, &(s, t)) in active_pairs.iter().enumerate() {
                    if let Some((w, meet)) = self.dials_path_bidir(
                        &forward_neighbors,
                        &reverse_neighbors,
                        s,
                        t,
                        best_weight,
                    ) {
                        best_index = i;
                        best_pair = Some((s, t));
                        best_weight = w;

                        best_forward_data.copy_from_slice(&self.forward_data);
                        best_reverse_data.copy_from_slice(&self.reverse_data);
                        best_meet = meet;
                    }
                }

                if let Some(pair) = best_pair {
                    active_pairs.swap_remove(best_index);

                    if let Some(original_idx) = pairs.iter().position(|&p| p == pair) {
                        used_pairs.insert(original_idx);
                    }

                    let path = self.rebuild_path_bidir_from(
                        pair.0,
                        pair.1,
                        best_meet,
                        &best_forward_data,
                        &best_reverse_data,
                    );
                    ordered_removables.extend(&path);

                    for v in path {
                        for &u in neighbors[v].iter() {
                            let v_adj_pos = self.tail_adj_pos[&(u, v)];
                            forward_neighbors[u][v_adj_pos].1 = 0;
                            let v_rev_pos = self.rev_tail_adj_pos[&(u, v)];
                            reverse_neighbors[u][v_rev_pos].1 = 0;
                        }
                    }
                } else {
                    break;
                }
            }
        }

        let mut seen = IntSet::from_iter(pairs.iter().flat_map(|&(s, t)| [s, t]));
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

        let mut router = DialsBiDirUndirectedRouter::new(None);

        let mut passed_test = true;
        let mut tests_processed = 0;
        let mut total_failures = 0;
        let mut gap_greater_than_1_count = 0;

        let num_tests = 2_000;
        let wp_pairs_vec = ed.generate_wp_pairs_seeded(num_tests, false, None);
        for (i, &(s_wp, t_wp)) in wp_pairs_vec.iter().enumerate() {
            let s_idx = ed.waypoint_to_index[&s_wp];
            let t_idx = ed.waypoint_to_index[&t_wp];

            // Test isolatation
            // if i != 221 {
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

        if !passed_test {
            println!("total failures: {} of {}", total_failures, tests_processed);
            println!("gap greater than 1 count: {}", gap_greater_than_1_count);
        }
        assert!(passed_test);
    }

    #[test]
    fn test_pairs_are_connected() {
        let ed = ExplorationData::load_from_json(None);

        let mut test_router = DialsBiDirUndirectedRouter::new(None);

        let wp_pairs_vec = test_router
            .exploration_data
            .generate_wp_pairs_seeded(50, false, None);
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

        let mut router = DialsBiDirUndirectedRouter::new(None);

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
            "Total exploration cost after shared-path optimization did not match expected value"
        );
    }
}
