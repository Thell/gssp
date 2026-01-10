// Best so far A and B
// new_dials_bidir_undirected.rs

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

use crate::new_common::{PDBatchGenerator, canonicalize_pairs};

use super::new_common::ExplorationData;
use fixedbitset::FixedBitSet;
use nohash_hasher::{IntMap, IntSet};
use smallvec::SmallVec;

pub struct DialsBiDirHybridRouter {
    pub exploration_data: ExplorationData,

    // reference graph
    index_to_weight: Vec<u32>,
    index_to_in_neighbors: Vec<SmallVec<[usize; 4]>>,
    index_to_out_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>>,
    index_to_in_neighbors_pos: Vec<IntMap<usize, usize>>,

    // PD generator
    batch_generator: PDBatchGenerator,

    // Dial's BiDir
    forward_data: Vec<(u32, u32)>, // (distance, predecessor)
    reverse_data: Vec<(u32, u32)>,
    forward_buckets: [Vec<usize>; 4],
    reverse_buckets: [Vec<usize>; 4],
    dials_touched_indices: FixedBitSet,
}

impl DialsBiDirHybridRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);

        let index_to_weight = exploration_data.index_to_weight.clone();
        let index_to_in_neighbors = exploration_data.index_to_in_neighbors.clone();
        let index_to_out_neighbors_weighted =
            exploration_data.index_to_out_neighbors_weighted.clone();
        let index_to_in_neighbors_pos = exploration_data.index_to_in_neighbors_pos.clone();

        let batch_generator = PDBatchGenerator::new(&exploration_data);

        let num_nodes = exploration_data.num_nodes;

        DialsBiDirHybridRouter {
            exploration_data,
            index_to_weight,
            index_to_in_neighbors,
            index_to_out_neighbors_weighted,
            index_to_in_neighbors_pos,
            batch_generator,
            forward_data: vec![(u32::MAX, u32::MAX); num_nodes],
            reverse_data: vec![(u32::MAX, u32::MAX); num_nodes],
            forward_buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
            reverse_buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
            dials_touched_indices: FixedBitSet::with_capacity(num_nodes),
        }
    }

    pub fn query_wp(&mut self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
        let start_node = *self.exploration_data.waypoint_to_index.get(&start_wp)?;
        let goal_node = *self.exploration_data.waypoint_to_index.get(&goal_wp)?;

        let inbound_neighbors = self.index_to_in_neighbors.clone();
        let weights = self.index_to_weight.clone();
        let outbound_neighbors_weighted = self.index_to_out_neighbors_weighted.clone();
        let cutoff_distance = self.exploration_data.num_nodes as u32;

        if let Some((_, meet)) = self.dials_path_bidir(
            &inbound_neighbors,
            &weights,
            &outbound_neighbors_weighted,
            start_node,
            goal_node,
            cutoff_distance,
        ) {
            let path_indices = self.rebuild_path_bidir(start_node, goal_node, meet);
            Some(self.exploration_data.index_to_waypoint_many(&path_indices))
        } else {
            None
        }
    }

    pub fn rebuild_path_bidir(
        &self,
        start_node: usize,
        goal_node: usize,
        meet_node: usize,
    ) -> Vec<usize> {
        let mut start_to_meet_path = Vec::new();
        let mut current_node = meet_node;

        while current_node != start_node {
            start_to_meet_path.push(current_node);
            let predecessor = self.forward_data[current_node].1;
            if predecessor == u32::MAX {
                return Vec::new();
            }
            current_node = predecessor as usize;
        }
        start_to_meet_path.push(start_node);
        start_to_meet_path.reverse();

        let mut meet_to_goal_path = Vec::new();
        current_node = meet_node;
        while current_node != goal_node {
            let predecessor = self.reverse_data[current_node].1;
            if predecessor == u32::MAX {
                return Vec::new();
            }
            current_node = predecessor as usize;
            meet_to_goal_path.push(current_node);
        }

        start_to_meet_path
            .into_iter()
            .chain(meet_to_goal_path.into_iter())
            .collect()
    }

    pub fn rebuild_path_bidir_from(
        &self,
        start_node: usize,
        goal_node: usize,
        meet_node: usize,
        forward_data: &[(u32, u32)],
        reverse_data: &[(u32, u32)],
    ) -> Vec<usize> {
        let mut start_to_meet_path = Vec::new();
        let mut current_node = meet_node;

        while current_node != start_node {
            start_to_meet_path.push(current_node);
            let predecessor = forward_data[current_node].1;
            if predecessor == u32::MAX {
                return Vec::new();
            }
            current_node = predecessor as usize;
        }
        start_to_meet_path.push(start_node);
        start_to_meet_path.reverse();

        let mut meet_to_goal_path = Vec::new();
        current_node = meet_node;

        while current_node != goal_node {
            let predecessor = reverse_data[current_node].1;
            if predecessor == u32::MAX {
                return Vec::new();
            }
            current_node = predecessor as usize;
            meet_to_goal_path.push(current_node);
        }

        start_to_meet_path
            .into_iter()
            .chain(meet_to_goal_path.into_iter())
            .collect()
    }

    pub fn dials_path_bidir(
        &mut self,
        inbound_neighbors: &[SmallVec<[usize; 4]>],
        weights: &[u32],
        outbound_neighbors_weighted: &[SmallVec<[(usize, u32); 4]>],
        start_node: usize,
        goal_node: usize,
        cutoff_distance: u32,
    ) -> Option<(u32, usize)> {
        const MAX_WEIGHT: usize = 3;

        let n = outbound_neighbors_weighted.len();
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

        let mut best_distance = cutoff_distance;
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

                    for &(neighbor, weight) in &outbound_neighbors_weighted[current_node] {
                        let new_distance = current_distance + weight as u32;
                        if new_distance < self.forward_data[neighbor].0
                            && new_distance < best_distance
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
                    let current_node_weight = weights[current_node];

                    for &neighbor in &inbound_neighbors[current_node] {
                        let new_distance = current_distance + current_node_weight;
                        if new_distance < self.reverse_data[neighbor].0
                            && new_distance < best_distance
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

        let inbound_neighbors = self.index_to_in_neighbors.clone();
        let mut weights = self.index_to_weight.clone();
        let mut outbound_neighbors_weighted = self.index_to_out_neighbors_weighted.clone();

        // // All terminals of all pairs are paid for in advance with zero-weight augmentation
        pairs.iter().for_each(|pair| {
            for v in [pair.0, pair.1] {
                weights[v] = 0;
                let pos_map = &self.index_to_in_neighbors_pos[v];
                for &n in inbound_neighbors[v].iter() {
                    outbound_neighbors_weighted[n][pos_map[&n]].1 = 0;
                }
            }
        });

        let mut cutoffs_heap = self.exploration_data.generate_cutoff_heap(&pairs);
        let mut used_pairs = FixedBitSet::with_capacity(pairs.len());

        // Path rebuilding for the best pair of each round of augmentation.
        // SAFETY: Can not rely on struct's predecessor arrays as they are scratch space.
        let mut best_forward_data = vec![(u32::MAX, u32::MAX); self.forward_data.len()];
        let mut best_reverse_data = vec![(u32::MAX, u32::MAX); self.reverse_data.len()];
        let mut best_meet: usize = usize::MAX;

        // NOTE: Variant A
        for batch in self.batch_generator.generate_pair_batches(&pairs, 50) {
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
                        &inbound_neighbors,
                        &weights,
                        &outbound_neighbors_weighted,
                        s,
                        t,
                        best_weight,
                    ) {
                        if w < best_weight {
                            best_index = i;
                            best_pair = Some((s, t));
                            best_weight = w;

                            best_forward_data.copy_from_slice(&self.forward_data);
                            best_reverse_data.copy_from_slice(&self.reverse_data);
                            best_meet = meet;

                            if w == 0 {
                                break;
                            }
                        }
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
                        weights[v] = 0;
                        let pos_map = &self.index_to_in_neighbors_pos[v];
                        for &n in inbound_neighbors[v].iter() {
                            outbound_neighbors_weighted[n][pos_map[&n]].1 = 0;
                        }
                    }
                } else {
                    break;
                }
            }
        }

        // NOTE: Variant B
        // let pair_index_to_pair_key: IntMap<usize, (usize, usize)> = pairs
        //     .iter()
        //     .enumerate()
        //     .map(|(i, &(s, t))| (i, (s, t)))
        //     .collect();

        // let batches =
        //     self.batch_generator
        //         .generate_pair_index_batches(&pairs, &pair_index_to_pair_key, 50);

        // for batch in batches {
        //     loop {
        //         // Extract tightest remaining cutoff from heap (skipping used pairs)
        //         // This serves as the starting upper bound for the current batch
        //         let mut initial_cutoff = u32::MAX;
        //         while let Some(Reverse((w, idx))) = cutoffs_heap.pop() {
        //             if !used_pairs.contains(idx) {
        //                 initial_cutoff = w as u32;
        //                 cutoffs_heap.push(Reverse((w, idx)));
        //                 break;
        //             }
        //         }

        //         let mut best_index = usize::MAX;
        //         let mut best_weight = initial_cutoff;

        //         for &pair_index in &batch {
        //             if used_pairs.contains(pair_index) {
        //                 continue;
        //             }

        //             let &(s, t) = &pair_index_to_pair_key[&pair_index];

        //             // // Capture pairs connected as a side-effect of connecting other pairs.
        //             // if self.dstree.query(s, t) {
        //             //     used_pairs.insert(pair_index);
        //             //     continue;
        //             // }

        //             if let Some((w, meet)) = self.dials_path_bidir(
        //                 &inbound_neighbors,
        //                 &weights,
        //                 &outbound_neighbors_weighted,
        //                 s,
        //                 t,
        //                 best_weight,
        //             ) {
        //                 if w < best_weight {
        //                     best_index = pair_index;
        //                     best_weight = w;
        //                     best_meet = meet;

        //                     // SAFETY: Struct's predecessor arrays are scratch arrays so capture
        //                     // them before we overwrite them with the next pair's predecessors
        //                     best_forward_data.copy_from_slice(&self.forward_data);
        //                     best_reverse_data.copy_from_slice(&self.reverse_data);

        //                     if w == 0 {
        //                         break;
        //                     }
        //                 }
        //             }
        //         }

        //         if best_index == usize::MAX {
        //             break;
        //         }
        //         used_pairs.insert(best_index);

        //         let (s, t) = pair_index_to_pair_key[&best_index];
        //         let path = self.rebuild_path_bidir_from(
        //             s,
        //             t,
        //             best_meet,
        //             &best_forward_data,
        //             &best_reverse_data,
        //         );
        //         ordered_removables.extend(&path);

        //         // Zero-weight augmentation to encourage shared paths.
        //         // Once a node is settled all incoming edges are free
        //         // and all intermediate nodes are connected.
        //         for v in path {
        //             weights[v] = 0;
        //             let pos_map = &self.index_to_in_neighbors_pos[v];
        //             for &n in inbound_neighbors[v].iter() {
        //                 outbound_neighbors_weighted[n][pos_map[&n]].1 = 0;
        //             }
        //         }
        //     }
        // }

        // Remove duplicates (omit pair terminals)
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

        let mut router = DialsBiDirHybridRouter::new(None);

        let mut passed_test = true;
        let mut tests_processed = 0;
        let mut total_failures = 0;
        let mut gap_greater_than_1_count = 0;

        let num_tests = 2_000;
        let wp_pairs_vec = ed.generate_pairs_seeded(num_tests, false, None);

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
                    let router_cost: u32 = router_costs.iter().sum();

                    let dijkstra_wp_path = ed.index_to_waypoint_many(&dijkstra_path);
                    let dijkstra_costs = ed.waypoint_to_weight_many(&dijkstra_wp_path);
                    let dijkstra_cost: u32 = dijkstra_costs.iter().sum();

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

        let mut test_router = DialsBiDirHybridRouter::new(None);

        // let wp_pairs_vec = test_router
        //     .exploration_data
        //     .generate_pairs_seeded(55, false, Some(1));
        let wp_pairs_vec = vec![
            (1101, 1172),
            (1843, 1365),
            (1881, 631),
            (1629, 1784),
            (24, 613),
            (2046, 432),
            (1020, 703),
            (611, 1780),
            (1830, 633),
            (159, 1534),
            (1161, 1611),
            (1824, 1522),
            (629, 1780),
            (1534, 1719),
            (1623, 1622),
            (1770, 1911),
            (2025, 1543),
            (633, 1370),
            (431, 2050),
            (623, 176),
            (857, 1831),
            (658, 1339),
            (957, 344),
            (1318, 714),
            (1712, 1768),
            (1608, 2040),
            (27, 1754),
            (653, 1161),
            (1888, 45),
            (1163, 805),
            (1201, 2028),
            (443, 1903),
            (627, 1717),
            (1830, 1032),
            (5, 373),
            (850, 401),
            (1076, 901),
            (1770, 1834),
            (1066, 676),
            (1696, 480),
            (659, 2049),
            (1379, 136),
            (1892, 1022),
            (25, 2017),
            (2025, 1021),
            (22, 409),
            (1344, 43),
            (1871, 1747),
            (1316, 701),
            (1822, 435),
            (439, 835),
            (1213, 1632),
            (1602, 911),
            (632, 1046),
            (718, 909),
            (156, 373),
            (1715, 1023),
            (1637, 2031),
            (1911, 2020),
            (908, 1912),
            (1005, 835),
            (1364, 24),
            (1850, 1219),
            (1790, 1338),
            (159, 179),
            (1539, 626),
            (1391, 1757),
            (1707, 156),
            (303, 1653),
            (1627, 1165),
            (1074, 1064),
            (62, 1010),
            (1861, 1207),
            (901, 1010),
            (1022, 1094),
            (1100, 2008),
            (904, 711),
            (1189, 405),
            (660, 807),
            (1506, 1687),
            (1147, 1094),
            (373, 1719),
            (676, 65),
            (1772, 1632),
            (1651, 1620),
            (1561, 1714),
            (1021, 1832),
            (1148, 669),
            (1812, 852),
            (673, 451),
            (1352, 1844),
            (1165, 1815),
            (1302, 471),
            (45, 451),
            (144, 1636),
            (2030, 1312),
            (25, 1514),
            (1170, 1336),
            (2004, 1641),
            (616, 1530),
            (1696, 1848),
            (1776, 21),
            (1614, 2043),
            (488, 152),
            (439, 1743),
            (2044, 1029),
            (1691, 188),
            (1899, 1908),
            (1888, 655),
            (1151, 1383),
            (102, 1662),
            (1714, 612),
            (831, 105),
            (2042, 663),
            (958, 1036),
            (1744, 1512),
            (1769, 1835),
            (323, 1856),
            (1167, 110),
            (2025, 1863),
            (1698, 1205),
            (109, 834),
            (401, 663),
            (202, 1504),
            (1501, 904),
            (1161, 1794),
            (64, 160),
            (1091, 952),
            (1056, 1620),
            (479, 2013),
            (1003, 1008),
            (1910, 1772),
            (2041, 1808),
            (1027, 2030),
            (2014, 2001),
            (1344, 2045),
            (835, 1664),
            (727, 1529),
            (49, 134),
            (1616, 1321),
            (1388, 1145),
            (1695, 1659),
            (1553, 1205),
            (42, 408),
            (1101, 1800),
            (48, 675),
            (1751, 1817),
            (1809, 1819),
            (1218, 1845),
            (1095, 904),
            (727, 1075),
            (1220, 1610),
            (855, 1032),
            (1315, 1615),
            (672, 1775),
            (1390, 1382),
            (1817, 1139),
            (672, 1193),
            (1838, 1136),
            (1645, 1825),
            (134, 1823),
            (720, 1825),
            (2020, 431),
            (1053, 1739),
            (1345, 440),
            (1814, 1757),
            (1617, 722),
            (441, 1388),
            (1875, 613),
            (1693, 1134),
            (1016, 1073),
            (672, 1023),
            (955, 906),
            (443, 1629),
            (1657, 707),
            (957, 1907),
            (1623, 856),
            (1883, 1871),
            (5, 1532),
            (1669, 1334),
        ];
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
            ed.all_have_paths(&test_result_idx, &idx_pairs_vec);

            // test_router.greedy_shortest_shared_paths_dbg(&idx_pairs_vec);
            assert!(false);
        }
    }

    #[test]
    fn test_basic_greedy_shortest_shared_paths_correctness() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DialsBiDirHybridRouter::new(None);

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

        let mut router = DialsBiDirHybridRouter::new(None);

        let ordered_removables = router.greedy_shortest_shared_paths(&idx_pairs);

        let ordered_removables_wp = ed.index_to_waypoint_many(&ordered_removables);
        println!("ordered_removables_wp: {ordered_removables_wp:?}");

        let mut costs = ed.waypoint_to_weight_many(&ordered_removables_wp);
        for (s, t) in test_pairs {
            let s_idx = ed.waypoint_to_index[&s];
            let t_idx = ed.waypoint_to_index[&t];
            costs.push(ed.index_to_weight[s_idx]);
            costs.push(ed.index_to_weight[t_idx]);
        }
        println!("costs: {costs:?}");
        let total_cost: u32 = costs.iter().sum();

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

        let mut router = DialsBiDirHybridRouter::new(None);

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
                costs.push(ed.index_to_weight[s_idx]);
                seen_terminals.insert(s_idx);
            }
            if !seen_terminals.contains(&t_idx) {
                costs.push(ed.index_to_weight[t_idx]);
                seen_terminals.insert(t_idx);
            }
        }
        println!("post terminal addition costs: {costs:?}");
        let total_cost: u32 = costs.iter().sum();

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
