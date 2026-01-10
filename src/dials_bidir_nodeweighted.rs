// dials_nw_bidir_pd.rs

// NOTE: This files active version of the Dial's algorithm is based on the undirected node weighted
// exploration planar graph.
// Because the only way to handle super root cases is to exploit directedness (using inbound only)
// the Dial's algorithm must special-case the super root case.
//
// This could be avoided by using both an inbound_neighbors and an outbound_neighbors collection
// which would allow a super root case to be handled in the same fashion as the edge weighted
// routers.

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

use crate::common::canonicalize_pairs;

use super::common::{ExplorationData, PDBatchGenerator};
use fixedbitset::FixedBitSet;
use nohash_hasher::{IntMap, IntSet};
use smallvec::SmallVec;

pub struct DialsBiDirNodeWeightedRouter {
    exploration_data: ExplorationData,

    // reference graph
    pub weights: Vec<u8>, // pub for benching

    // PD generator
    batch_generator: PDBatchGenerator,

    // BiDir
    forward_data: Vec<(u32, u32)>, // (distance, predecessor)
    reverse_data: Vec<(u32, u32)>,
    forward_buckets: [SmallVec<[usize; 32]>; 4],
    reverse_buckets: [SmallVec<[usize; 32]>; 4],
    dials_touched_indices: FixedBitSet,
}

impl DialsBiDirNodeWeightedRouter {
    pub fn new(path: Option<&str>) -> Self {
        let ed = ExplorationData::load_from_json(path);

        let weights = ed
            .index_to_weight
            .iter()
            .map(|(_, w)| *w as u8)
            .collect::<Vec<_>>();

        let batch_generator = PDBatchGenerator::new(&ed);
        let num_nodes = ed.num_nodes.clone();

        Self {
            exploration_data: ed,
            weights,
            batch_generator,
            forward_data: vec![(u32::MAX, u32::MAX); num_nodes],
            reverse_data: vec![(u32::MAX, u32::MAX); num_nodes],
            forward_buckets: Default::default(),
            reverse_buckets: Default::default(),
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

    pub fn query_wp(&mut self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
        let start_idx = *self.exploration_data.waypoint_to_index.get(&start_wp)?;
        let goal_idx = *self.exploration_data.waypoint_to_index.get(&goal_wp)?;

        let neighbors = self.exploration_data.index_to_neighbors.clone();
        let weights = self.weights.clone();

        let cutoff = u32::MAX;

        if let Some((_, meet)) =
            self.dials_bidir_node_weighted(&neighbors, &weights, start_idx, goal_idx, cutoff)
        {
            let path_indices = self.rebuild_path_bidir(start_idx, goal_idx, meet);
            Some(self.exploration_data.index_to_waypoint_many(&path_indices))
        } else {
            None
        }
    }

    /// Uses struct's latest predeccesor data
    pub fn rebuild_path_bidir(&self, start: usize, goal: usize, meet: usize) -> Vec<usize> {
        let mut left = Vec::new();
        let mut cur = meet;

        while cur != start && self.forward_data[cur].1 != u32::MAX {
            left.push(cur);
            cur = self.forward_data[cur].1 as usize;
        }
        left.push(start);
        left.reverse();

        let mut right = Vec::new();
        let mut cur = meet;
        while cur != goal && self.reverse_data[cur].1 != u32::MAX {
            cur = self.reverse_data[cur].1 as usize;
            right.push(cur);
        }

        left.into_iter().chain(right.into_iter()).collect()
    }

    /// Uses passed in predecessor data
    pub fn rebuild_path_bidir_from(
        &self,
        start: usize,
        goal: usize,
        meet: usize,
        forward_data: &[(u32, u32)],
        reverse_data: &[(u32, u32)],
    ) -> Vec<usize> {
        let mut left = Vec::new();
        let mut cur = meet;

        while cur != start && forward_data[cur].1 != u32::MAX {
            left.push(cur);
            cur = forward_data[cur].1 as usize;
        }
        left.push(start);
        left.reverse();

        let mut right = Vec::new();
        let mut cur = meet;
        while cur != goal && reverse_data[cur].1 != u32::MAX {
            cur = reverse_data[cur].1 as usize;
            right.push(cur);
        }

        left.into_iter().chain(right.into_iter()).collect()
    }

    pub fn dials_bidir_node_weighted(
        &mut self,
        neighbors: &[SmallVec<[usize; 4]>],
        weights: &Vec<u8>,
        start_node: usize,
        goal_node: usize,
        cutoff: u32,
    ) -> Option<(u32, usize)> {
        const MAX_WEIGHT: usize = 3; // assumes node_weight[i] in [0..=3]

        let n = neighbors.len();
        if start_node >= n || goal_node >= n {
            return None;
        }
        if start_node == goal_node {
            return Some((0, start_node));
        }

        // SAFETY: Special-case handling for super-root...
        // When using the node weighted approach with a goal of super-root, we
        // need to ensure that the can not have 'shortcuts' between other nodes.
        // This is done by forcing the meet node to be the super-root on the reverse
        // path, and ensuring the super root is not entered as a neighbor on the
        // forward path, which forces the forward path to expand to the super root.
        let super_root_index = self.exploration_data.waypoint_to_index[&99999];
        let goal_is_super_root = goal_node == super_root_index;

        for idx in self.dials_touched_indices.ones() {
            self.forward_data[idx] = (u32::MAX, u32::MAX); // (distance, predecessor)
            self.reverse_data[idx] = (u32::MAX, u32::MAX);
        }
        self.dials_touched_indices.clear();

        for bucket in &mut self.forward_buckets {
            bucket.clear();
        }
        for bucket in &mut self.reverse_buckets {
            bucket.clear();
        }

        self.forward_data[start_node].0 = 0;
        self.reverse_data[goal_node].0 = 0;

        self.forward_buckets[0].push(start_node);
        self.reverse_buckets[0].push(goal_node);

        self.dials_touched_indices.insert(start_node);
        self.dials_touched_indices.insert(goal_node);

        let mut forward_layer: u32 = 0;
        let mut reverse_layer: u32 = 0;

        let mut forward_bucket_index: usize = 0;
        let mut reverse_backet_index: usize = 0;

        let mut best_distance = cutoff;
        let mut best_meet_node: Option<usize> = None;

        let mut have_forward = false;
        let mut have_reverse = false;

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
                    have_forward = true;
                    let current_distance = self.forward_data[current_node].0;

                    // forward side can only help if reverse side can still contribute
                    let forward_cap = best_distance.saturating_sub(reverse_layer);

                    for &neighbor in &neighbors[current_node] {
                        // NOTE: Special-case handling for super-root
                        if neighbor == super_root_index && !goal_is_super_root {
                            continue;
                        }

                        let new_distance = current_distance + weights[neighbor] as u32;

                        if new_distance < self.forward_data[neighbor].0
                            && new_distance < forward_cap
                        {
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
                    have_reverse = true;
                    let current_distance = self.reverse_data[current_node].0;

                    // reverse side can only help if forward side can still contribute
                    let reverse_cap = best_distance.saturating_sub(forward_layer);

                    for &neighbor in &neighbors[current_node] {
                        let new_distance = current_distance + weights[current_node] as u32;

                        if new_distance < self.reverse_data[neighbor].0
                            && new_distance < reverse_cap
                        {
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
        let pair_index_to_pair_key: IntMap<usize, (usize, usize)> = pairs
            .iter()
            .enumerate()
            .map(|(i, &(s, t))| (i, (s, t)))
            .collect();

        let super_root_index = self.exploration_data.waypoint_to_index[&99999];
        let mut neighbors = self.exploration_data.index_to_neighbors.clone();
        for (i, n) in neighbors.iter_mut().enumerate() {
            if self.exploration_data.nodes[i].is_base_town {
                n.push(super_root_index);
            }
        }
        let mut weights = self.weights.clone();

        let mut cutoffs_heap = self.generate_cutoff_heap(&pairs);
        let mut used_pairs = FixedBitSet::with_capacity(pairs.len());

        // Path rebuilding for the best pair of each round of augmentation.
        // SAFETY: Can not rely on struct's predecessor arrays as they are scratch space.
        let mut best_meet = usize::MAX;
        let mut best_forward_data = vec![(u32::MAX, u32::MAX); self.forward_data.len()];
        let mut best_reverse_data = vec![(u32::MAX, u32::MAX); self.reverse_data.len()];

        let pair_batches =
            self.batch_generator
                .generate_pair_index_batches(&pairs, &pair_index_to_pair_key, 50);

        for batch in pair_batches {
            loop {
                // Extract tightest remaining cutoff from heap (skipping used pairs)
                // This serves as the starting upper bound for the current batch
                let mut initial_cutoff = u32::MAX;
                while let Some(Reverse((w, idx))) = cutoffs_heap.pop() {
                    if !used_pairs.contains(idx) {
                        initial_cutoff = w as u32;
                        cutoffs_heap.push(Reverse((w, idx)));
                        break;
                    }
                }

                let mut best_index = usize::MAX;
                let mut best_weight = initial_cutoff;

                for &pair_index in &batch {
                    if used_pairs.contains(pair_index) {
                        continue;
                    }

                    let &(s, t) = &pair_index_to_pair_key[&pair_index];

                    if let Some((w, meet)) =
                        self.dials_bidir_node_weighted(&neighbors, &weights, s, t, best_weight)
                    {
                        best_index = pair_index;
                        best_weight = w;
                        best_meet = meet;

                        // SAFETY: Struct's predecessor arrays are scratch arrays so capture
                        // them before we overwrite them with the next pair's predecessors
                        best_forward_data.copy_from_slice(&self.forward_data);
                        best_reverse_data.copy_from_slice(&self.reverse_data);

                        if w == 0 {
                            break;
                        }
                    }
                }

                if best_index == usize::MAX {
                    break;
                }
                used_pairs.insert(best_index);

                let (s, t) = pair_index_to_pair_key[&best_index];
                let path = {
                    self.rebuild_path_bidir_from(
                        s,
                        t,
                        best_meet,
                        &best_forward_data,
                        &best_reverse_data,
                    )
                };
                ordered_removables.extend(&path);

                // Zero-weight augmentation to encourage shared paths.
                // Once a node is settled all incoming edges are free.
                for u in path {
                    weights[u] = 0;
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

        let mut router = DialsBiDirNodeWeightedRouter::new(None);

        let mut passed_test = true;
        let mut tests_processed = 0;
        let mut total_failures = 0;
        let mut gap_greater_than_1_count = 0;

        let num_tests = 2_000;
        let pairs = ed.generate_wp_pairs_seeded(num_tests, false, Some(5));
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
