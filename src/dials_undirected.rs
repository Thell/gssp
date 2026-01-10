// dials.rs

/// Implementation of the Dial's algorithm.
///
/// Static reference graph details:
/// * Node weighted planar graph node weights in range 0..=3
/// * 947 nodes and 2149 edges
/// * 472 leaf nodes; 386 degree 2 to 4 nodes; 89 >= 5 degree nodes
/// * Bi-directional anti-parallel edges with head node weight as edge weight
///
use std::cmp::Reverse;
use std::collections::BinaryHeap;

// use crate::common::canonicalize_pairs;

use super::common::{ExplorationData, PDBatchGenerator};
use nohash_hasher::IntSet;
use rapidhash::RapidHashMap;
use smallvec::SmallVec;

pub struct DialsUndirectedRouter {
    pub exploration_data: ExplorationData,

    // Reference graph
    tail_adj_pos: RapidHashMap<(usize, usize), usize>,

    // PD generator
    batch_generator: PDBatchGenerator,

    // Dials
    distances: Vec<u32>,
    predecessors: Vec<u32>,
    buckets: [Vec<usize>; 4],
}

impl DialsUndirectedRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let tail_adj_pos = exploration_data.arc_key_tail_adj_index.clone();
        let batch_generator = PDBatchGenerator::new(&exploration_data);
        let num_nodes = exploration_data.num_nodes;

        DialsUndirectedRouter {
            exploration_data,
            tail_adj_pos,
            batch_generator,
            distances: vec![u32::MAX; num_nodes],
            predecessors: vec![u32::MAX; num_nodes],
            buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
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

        if self.dials_path(&adj, start_idx, goal_idx, cutoff).is_some() {
            let path_indices = self.rebuild_path(start_idx, goal_idx);
            Some(self.exploration_data.index_to_waypoint_many(&path_indices))
        } else {
            None
        }
    }

    pub fn rebuild_path(&self, start: usize, goal: usize) -> Vec<usize> {
        let mut path = Vec::new();
        let mut current_idx = goal;

        while current_idx != start {
            path.push(current_idx);
            let p = self.predecessors[current_idx];
            if p == u32::MAX {
                return Vec::new();
            }
            current_idx = p as usize;
        }

        path.push(start);
        path.reverse();
        path
    }

    fn rebuild_path_from(&self, preds: &[u32], pair: &(usize, usize)) -> Vec<usize> {
        let mut path = Vec::with_capacity(preds.len());
        let mut current_idx = pair.1;
        let start = pair.0;

        while current_idx != start {
            path.push(current_idx);
            let p = preds[current_idx];
            if p == u32::MAX {
                return Vec::new();
            }
            current_idx = p as usize;
        }

        path.push(start);
        path.reverse();
        path
    }

    pub fn dials_path(
        &mut self,
        adjacency: &[SmallVec<[(usize, usize); 4]>],
        start: usize,
        goal: usize,
        cutoff: u32,
    ) -> Option<u32> {
        const MAX_WEIGHT: usize = 3;

        if start >= self.distances.len() || goal >= self.distances.len() {
            return None;
        }

        self.distances.fill(u32::MAX);
        self.predecessors.fill(u32::MAX);
        for bucket in &mut self.buckets {
            bucket.clear();
        }

        self.distances[start] = 0;
        self.buckets[0].push(start);

        let mut current_distance = 0u32;
        let mut current_bucket_index = 0usize;

        loop {
            let current_node_index = loop {
                if let Some(node_index) = self.buckets[current_bucket_index].pop() {
                    break node_index;
                }

                current_distance += 1;
                if current_distance >= cutoff {
                    return None;
                }

                current_bucket_index = (current_bucket_index + 1) & MAX_WEIGHT;
            };

            let base_distance = self.distances[current_node_index];
            if base_distance < current_distance {
                continue;
            }

            if current_node_index == goal {
                return Some(base_distance);
            }

            if base_distance >= cutoff {
                continue;
            }

            for &(neighbor_index, edge_weight) in &adjacency[current_node_index] {
                let edge_weight_u32 = edge_weight as u32;
                let new_distance = base_distance + edge_weight_u32;

                if new_distance >= cutoff {
                    break;
                }

                if new_distance < self.distances[neighbor_index] {
                    self.distances[neighbor_index] = new_distance;
                    self.predecessors[neighbor_index] = current_node_index as u32;
                    let new_bucket_idx = (new_distance as usize) & MAX_WEIGHT;
                    self.buckets[new_bucket_idx].push(neighbor_index);
                }
            }
        }
    }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        if pairs.is_empty() {
            return Vec::new();
        }

        // NOTE: Sorting pairs first by target then by source gives better approximations.
        // I am unsure why, but this router can not seem to handle canonicalization and it
        // results in disconnected graphs... since, this is a soon to be retired router
        // I am going to leave this.
        // let mut pairs = canonicalize_pairs(pairs);
        let mut pairs = pairs.to_vec();
        pairs.sort_by_key(|&(s, t)| (t, s));

        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        let neighbors = self.exploration_data.index_to_neighbors.clone();
        let mut adj = self.exploration_data.index_to_weighted_neighbors.clone();
        let mut cutoffs_heap = self.generate_cutoff_heap(&pairs);
        let mut used_pairs = vec![false; pairs.len()];

        let mut best_pred = vec![u32::MAX; self.predecessors.len()];

        for batch in self.generate_pair_batches(&pairs, 50) {
            let mut active_pairs = batch.to_vec();

            loop {
                let mut initial_cutoff = u32::MAX;
                while let Some(Reverse((w, idx))) = cutoffs_heap.pop() {
                    if !used_pairs[idx] {
                        initial_cutoff = w as u32;
                        cutoffs_heap.push(Reverse((w, idx)));
                        break;
                    }
                }

                let mut best_index = usize::MAX;
                let mut best_pair = None;
                let mut best_weight = initial_cutoff;

                for (i, &(s, t)) in active_pairs.iter().enumerate() {
                    if let Some(w) = self.dials_path(&adj, s, t, best_weight) {
                        best_index = i;
                        best_pair = Some((s, t));
                        best_weight = w;

                        best_pred.copy_from_slice(&self.predecessors);
                    }
                }

                if let Some(pair) = best_pair {
                    active_pairs.swap_remove(best_index);

                    if let Some(original_idx) = pairs.iter().position(|&p| p == pair) {
                        used_pairs[original_idx] = true;
                    }

                    let path = self.rebuild_path_from(&best_pred, &pair);
                    ordered_removables.extend(&path);

                    for v in path {
                        for &u in neighbors[v].iter() {
                            let v_adj_pos = self.tail_adj_pos[&(u, v)];
                            adj[u][v_adj_pos].1 = 0;
                        }
                    }
                    // for window in path.windows(2) {
                    //     let &[u, v] = window else { continue };
                    //     let v_adj_pos = self.tail_adj_pos[&(u, v)];
                    //     let u_adj_pos = self.tail_adj_pos[&(v, u)];
                    //     adj[u][v_adj_pos].1 = 0;
                    //     adj[v][u_adj_pos].1 = 0;
                    // }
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

        let mut router = DialsUndirectedRouter::new(None);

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

        let mut test_router = DialsUndirectedRouter::new(None);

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

        let mut router = DialsUndirectedRouter::new(None);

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
