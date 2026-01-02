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

use crate::common::PDBatchGenerator;

use super::common::ExplorationData;
use nohash_hasher::IntSet;
use rapidhash::RapidHashMap;
use smallvec::SmallVec;

pub struct DialsBiDirRouter {
    pub exploration_data: ExplorationData,

    // PD generator
    batch_generator: PDBatchGenerator,

    // Dial's BiDir
    dist_f: Vec<u32>,
    dist_b: Vec<u32>,
    pred_f: Vec<u32>,
    pred_b: Vec<u32>,
    buckets_f: [Vec<usize>; 4],
    buckets_b: [Vec<usize>; 4],
}

impl DialsBiDirRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let batch_generator = PDBatchGenerator::new(&exploration_data);
        let num_nodes = exploration_data.num_nodes;

        DialsBiDirRouter {
            exploration_data,
            batch_generator,
            dist_f: vec![u32::MAX; num_nodes],
            dist_b: vec![u32::MAX; num_nodes],
            pred_f: vec![u32::MAX; num_nodes],
            pred_b: vec![u32::MAX; num_nodes],
            buckets_f: std::array::from_fn(|_| Vec::with_capacity(32)),
            buckets_b: std::array::from_fn(|_| Vec::with_capacity(32)),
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
            let p = self.pred_f[cur];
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
            let p = self.pred_b[cur];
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
        pred_f: &[u32],
        pred_b: &[u32],
    ) -> Vec<usize> {
        let mut left = Vec::new();
        let mut cur = meet;

        while cur != start {
            left.push(cur);
            let p = pred_f[cur];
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
            let p = pred_b[cur];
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
        adjacency: &[SmallVec<[(usize, usize); 4]>],
        rev_adjacency: &[SmallVec<[(usize, usize); 4]>],
        start: usize,
        goal: usize,
        cutoff: u32,
    ) -> Option<(u32, usize)> {
        const MAX_WEIGHT: usize = 3;

        let n = adjacency.len();
        if start >= n || goal >= n {
            return None;
        }
        if start == goal {
            return Some((0, start));
        }

        // reset
        self.dist_f.fill(u32::MAX);
        self.dist_b.fill(u32::MAX);
        self.pred_f.fill(u32::MAX);
        self.pred_b.fill(u32::MAX);
        for b in &mut self.buckets_f {
            b.clear();
        }
        for b in &mut self.buckets_b {
            b.clear();
        }

        self.dist_f[start] = 0;
        self.dist_b[goal] = 0;
        self.buckets_f[0].push(start);
        self.buckets_b[0].push(goal);

        // current distance layers (min unsettled distances)
        let mut layer_f: u32 = 0;
        let mut layer_b: u32 = 0;
        let mut idx_f: usize = 0;
        let mut idx_b: usize = 0;

        let mut best = cutoff;
        let mut meet_node: Option<usize> = None;

        let mut have_f = false;
        let mut have_b = false;

        loop {
            let mut progressed = false;

            // ---------- FORWARD ----------
            if layer_f < best {
                let node_opt = loop {
                    if let Some(u) = self.buckets_f[idx_f].pop() {
                        break Some(u);
                    }
                    layer_f += 1;
                    if layer_f >= best {
                        break None;
                    }
                    idx_f = (idx_f + 1) & MAX_WEIGHT;
                };

                if let Some(u) = node_opt {
                    progressed = true;
                    have_f = true;

                    let du = self.dist_f[u];

                    // relax neighbors (forward)
                    for &(v, w) in &adjacency[u] {
                        let nd = du + w as u32;
                        if nd < self.dist_f[v] && nd < cutoff {
                            self.dist_f[v] = nd;
                            self.pred_f[v] = u as u32;
                            self.buckets_f[(nd as usize) & MAX_WEIGHT].push(v);
                        }
                    }

                    // meet only on popped node u
                    if self.dist_b[u] != u32::MAX {
                        let cand = du + self.dist_b[u];
                        if cand < best {
                            best = cand;
                            meet_node = Some(u);
                        }
                    }
                }
            }

            // ---------- BACKWARD ----------
            if layer_b < best {
                let node_opt = loop {
                    if let Some(u) = self.buckets_b[idx_b].pop() {
                        break Some(u);
                    }
                    layer_b += 1;
                    if layer_b >= best {
                        break None;
                    }
                    idx_b = (idx_b + 1) & MAX_WEIGHT;
                };

                if let Some(u) = node_opt {
                    progressed = true;
                    have_b = true;

                    let du = self.dist_b[u];

                    // relax neighbors (reverse edges)
                    for &(v, w) in &rev_adjacency[u] {
                        let nd = du + w as u32;
                        if nd < self.dist_b[v] && nd < cutoff {
                            self.dist_b[v] = nd;
                            self.pred_b[v] = u as u32;
                            self.buckets_b[(nd as usize) & MAX_WEIGHT].push(v);
                        }
                    }

                    // meet only on popped node u
                    if self.dist_f[u] != u32::MAX {
                        let cand = du + self.dist_f[u];
                        if cand < best {
                            best = cand;
                            meet_node = Some(u);
                        }
                    }
                }
            }

            if !progressed {
                break;
            }

            // canonical bidirectional stop condition
            if have_f && have_b && (layer_f + layer_b >= best) {
                break;
            }
        }

        meet_node.map(|m| (best, m))
    }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        if pairs.is_empty() {
            return Vec::new();
        }

        let mut cutoffs_heap = BinaryHeap::new();
        for (i, &(s, t)) in pairs.iter().enumerate() {
            let fp_weight = self.exploration_data.query_idx_distance(s, t);
            cutoffs_heap.push(Reverse((fp_weight, i)));
        }

        let mut adj = self.exploration_data.index_to_weighted_neighbors.clone();
        let tail_adj_pos = self.exploration_data.arc_key_tail_adj_index.clone();

        // ------------------------------------------------------------
        // Build reverse adjacency (same weights as forward edges)
        // ------------------------------------------------------------
        let mut rev = vec![SmallVec::<[(usize, usize); 4]>::new(); adj.len()];
        for u in 0..adj.len() {
            for &(v, w) in &adj[u] {
                rev[v].push((u, w));
            }
        }

        // ------------------------------------------------------------
        // Build reverse tail adjacency positions
        // ------------------------------------------------------------
        let mut rev_tail_adj_pos = RapidHashMap::<(usize, usize), usize>::default();

        for (v_idx, rev_neighbors) in rev.iter().enumerate() {
            for (pos, (u_idx, _)) in rev_neighbors.iter().enumerate() {
                // reverse edge is (v <- u)
                rev_tail_adj_pos.insert((v_idx, *u_idx), pos);
            }
        }

        let mut best_pred_f = vec![u32::MAX; self.pred_f.len()];
        let mut best_pred_b = vec![u32::MAX; self.pred_b.len()];
        let mut best_meet: usize = usize::MAX;

        let pair_batches: Vec<SmallVec<[(usize, usize); 4]>>;
        if pairs.len() <= 50 {
            pair_batches = vec![
                pairs
                    .iter()
                    .cloned()
                    .collect::<SmallVec<[(usize, usize); 4]>>(),
            ];
        } else {
            pair_batches = self.batch_generator.primal_dual_batch_generator(pairs);
        }
        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);
        let mut used_pairs = vec![false; pairs.len()];

        for batch in pair_batches {
            let mut active_pairs = batch.to_vec();

            loop {
                let mut best_index = usize::MAX;
                let mut best_pair = None;

                let mut initial_cutoff = u32::MAX;
                let mut heap_entry_found = false;
                while let Some(Reverse((w, idx))) = cutoffs_heap.pop() {
                    if !used_pairs[idx] {
                        initial_cutoff = w as u32;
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

                for (i, &(s, t)) in active_pairs.iter().enumerate() {
                    if let Some((w, meet)) = self.dials_path_bidir(&adj, &rev, s, t, best_weight) {
                        best_index = i;
                        best_pair = Some((s, t));
                        best_weight = w;
                        best_meet = meet;

                        best_pred_f.copy_from_slice(&self.pred_f);
                        best_pred_b.copy_from_slice(&self.pred_b);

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

                    let path = self.rebuild_path_bidir_from(
                        pair.0,
                        pair.1,
                        best_meet,
                        &best_pred_f,
                        &best_pred_b,
                    );
                    ordered_removables.extend(&path);

                    for window in path.windows(2) {
                        let &[u, v] = window else { continue };
                        let v_adj_pos = tail_adj_pos[&(u, v)];
                        let u_adj_pos = tail_adj_pos[&(v, u)];
                        adj[u][v_adj_pos].1 = 0;
                        adj[v][u_adj_pos].1 = 0;
                        let v_rev_pos = rev_tail_adj_pos[&(v, u)];
                        let u_rev_pos = rev_tail_adj_pos[&(u, v)];
                        rev[v][v_rev_pos].1 = 0;
                        rev[u][u_rev_pos].1 = 0;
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
    use rand::{Rng, SeedableRng, rngs::StdRng};

    #[test]
    fn test_pair_shortest_paths() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DialsBiDirRouter::new(None);

        let idx_to_wp = ed.index_to_waypoint.clone();
        let num_nodes = ed.num_nodes;

        let mut rng = StdRng::seed_from_u64(9999);
        let mut passed_test = true;
        let mut tests_processed = 0;
        let mut total_failures = 0;
        let num_tests = 2_000;
        let mut gap_greater_than_1_count = 0;

        for i in 0..num_tests {
            let s_idx = rng.random_range(0..num_nodes);
            let t_idx = rng.random_range(0..num_nodes);

            let s_wp = idx_to_wp[&s_idx];
            let t_wp = idx_to_wp[&t_idx];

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

        println!("total failures: {} of {}", total_failures, tests_processed);
        println!("gap greater than 1 count: {}", gap_greater_than_1_count);
        assert!(passed_test);
    }

    #[test]
    fn test_pairs_are_connected() {
        let ed = ExplorationData::load_from_json(None);

        let mut test_router = DialsBiDirRouter::new(None);

        let wp_pairs_vec = test_router.exploration_data.generate_pairs(50, None);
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

        let mut router = DialsBiDirRouter::new(None);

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
