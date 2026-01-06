// dials_bidir_directed.rs

/// Implementation of Bi-directional Dial's algorithm.
///
/// Static reference graph details:
/// * Node weighted planar graph node weights in range 0..=3
/// * 947 nodes and 2149 edges
/// * 472 leaf nodes; 386 degree 2 to 4 nodes; 89 >= 5 degree nodes
///
/// Key components:
/// * Bi-directional Dial's algorithm using directed edges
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

#[allow(unused)]
pub struct DialsBiDirDirectedRouter {
    pub exploration_data: ExplorationData,

    // reference graph
    outbound: Vec<SmallVec<[(usize, usize); 4]>>,
    inbound: Vec<SmallVec<[(usize, usize); 4]>>,
    pub weights: Vec<u32>, // pub for benching
    arc_key_to_weight_index: RapidHashMap<(usize, usize), usize>,

    // PD generator
    batch_generator: PDBatchGenerator,

    // Dial's BiDir
    forward_distance: Vec<u32>,
    reverse_distance: Vec<u32>,
    forward_predecessor: Vec<u32>,
    reverse_predecessor: Vec<u32>,
    forward_buckets: [Vec<usize>; 4],
    reverse_buckets: [Vec<usize>; 4],
    forward_in_frontier: Vec<bool>,
    reverse_in_frontier: Vec<bool>,
}

impl DialsBiDirDirectedRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let outbound = exploration_data.dir_outbound.clone();
        let inbound = exploration_data.dir_inbound.clone();
        let weights = exploration_data.dir_weights.clone();
        let arc_key_to_weight_index = exploration_data.dir_arc_key_to_weight_index.clone();

        let batch_generator = PDBatchGenerator::new(&exploration_data);
        let num_nodes = exploration_data.num_nodes;

        DialsBiDirDirectedRouter {
            exploration_data,
            outbound,
            inbound,
            weights,
            arc_key_to_weight_index,
            batch_generator,
            forward_distance: vec![u32::MAX; num_nodes],
            reverse_distance: vec![u32::MAX; num_nodes],
            forward_predecessor: vec![u32::MAX; num_nodes],
            reverse_predecessor: vec![u32::MAX; num_nodes],
            forward_buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
            reverse_buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
            forward_in_frontier: vec![false; num_nodes],
            reverse_in_frontier: vec![false; num_nodes],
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

        let weights = self.weights.clone();
        let cutoff = u32::MAX;

        let Some((_, meet)) = self.dials_path_bidir_directed(&weights, start_idx, goal_idx, cutoff)
        else {
            return None;
        };

        let path_indices = self.rebuild_path_bidir_from(
            start_idx,
            goal_idx,
            meet,
            &self.forward_predecessor,
            &self.reverse_predecessor,
        );

        Some(self.exploration_data.index_to_waypoint_many(&path_indices))
    }

    /// Uses struct's latest pred_f and pred_b values.
    pub fn rebuild_path_bidir(&self, start: usize, goal: usize, meet: usize) -> Vec<usize> {
        let mut left = Vec::new();
        let mut cur = meet;

        while cur != start {
            left.push(cur);
            let p = self.forward_predecessor[cur];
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
            let p = self.reverse_predecessor[cur];
            if p == u32::MAX {
                return Vec::new();
            }
            cur = p as usize;
            right.push(cur);
        }

        left.into_iter().chain(right.into_iter()).collect()
    }

    /// Uses passed in pred_f and pred_b values
    pub fn rebuild_path_bidir_from(
        &self,
        start: usize,
        goal: usize,
        meet: usize,
        pred_f: &[u32],
        pred_b: &[u32],
    ) -> Vec<usize> {
        // ----- FORWARD HALF -----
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

        // ----- BACKWARD HALF -----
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

    pub fn dials_path_bidir_directed(
        &mut self,
        weights: &[u32],
        start_node: usize,
        goal_node: usize,
        cutoff: u32,
    ) -> Option<(u32, usize)> {
        const MAX_WEIGHT: usize = 3;

        let num_nodes = self.exploration_data.num_nodes;
        if start_node >= num_nodes || goal_node >= num_nodes {
            return None;
        }
        if start_node == goal_node {
            return Some((0, start_node));
        }

        self.forward_distance.fill(u32::MAX);
        self.reverse_distance.fill(u32::MAX);
        self.forward_predecessor.fill(u32::MAX);
        self.reverse_predecessor.fill(u32::MAX);

        for bucket in &mut self.forward_buckets {
            bucket.clear();
        }
        for bucket in &mut self.reverse_buckets {
            bucket.clear();
        }

        self.forward_distance[start_node] = 0;
        self.reverse_distance[goal_node] = 0;

        self.forward_buckets[0].push(start_node);
        self.reverse_buckets[0].push(goal_node);

        let mut forward_layer: u32 = 0;
        let mut reverse_layer: u32 = 0;

        let mut forward_bucket_index: usize = 0;
        let mut reverse_bucket_index: usize = 0;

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

                    for &(neighbor, weight_index) in &self.outbound[current_node] {
                        let weight = weights[weight_index];
                        let new_distance = current_distance + weight;

                        if new_distance < self.forward_distance[neighbor]
                            && new_distance < forward_cap
                            && new_distance < cutoff
                        {
                            self.forward_distance[neighbor] = new_distance;
                            self.forward_predecessor[neighbor] = current_node as u32;
                            self.forward_buckets[(new_distance as usize) & MAX_WEIGHT]
                                .push(neighbor);
                        }
                    }

                    if self.reverse_distance[current_node] != u32::MAX {
                        let candidate = current_distance + self.reverse_distance[current_node];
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
                    let current_distance = self.reverse_distance[current_node];

                    // reverse side can only help if forward side can still contribute
                    let reverse_cap = best_distance.saturating_sub(forward_layer);

                    for &(neighbor, weight_index) in &self.inbound[current_node] {
                        let weight = weights[weight_index];
                        let new_distance = current_distance + weight;

                        if new_distance < self.reverse_distance[neighbor]
                            && new_distance < reverse_cap
                            && new_distance < cutoff
                        {
                            self.reverse_distance[neighbor] = new_distance;
                            self.reverse_predecessor[neighbor] = current_node as u32;
                            self.reverse_buckets[(new_distance as usize) & MAX_WEIGHT]
                                .push(neighbor);
                        }
                    }

                    if self.forward_distance[current_node] != u32::MAX {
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

            if let Some(_) = best_meet_node {
                if forward_layer + reverse_layer >= best_distance {
                    break;
                }
            }
        }

        best_meet_node.map(|m| (best_distance, m))
    }

    // // Type-2 #4 Implementation is comparable to base. Need to further analyze.
    // // It's a wash benchwise for up to 300 pairs. Keeping for reference right now.
    // pub fn dials_path_bidir_directed(
    //     &mut self,
    //     weights: &[u32],
    //     start_node: usize,
    //     goal_node: usize,
    //     cutoff: u32,
    // ) -> Option<(u32, usize)> {
    //     const MAX_WEIGHT: usize = 3;

    //     let num_nodes = self.exploration_data.num_nodes;
    //     if start_node >= num_nodes || goal_node >= num_nodes {
    //         return None;
    //     }
    //     if start_node == goal_node {
    //         return Some((0, start_node));
    //     }

    //     self.forward_distance.fill(u32::MAX);
    //     self.reverse_distance.fill(u32::MAX);
    //     self.forward_predecessor.fill(u32::MAX);
    //     self.reverse_predecessor.fill(u32::MAX);

    //     for bucket in &mut self.forward_buckets {
    //         bucket.clear();
    //     }
    //     for bucket in &mut self.reverse_buckets {
    //         bucket.clear();
    //     }

    //     self.forward_distance[start_node] = 0;
    //     self.reverse_distance[goal_node] = 0;

    //     self.forward_buckets[0].push(start_node);
    //     self.reverse_buckets[0].push(goal_node);

    //     let mut forward_layer: u32 = 0;
    //     let mut reverse_layer: u32 = 0;

    //     let mut forward_bucket_index: usize = 0;
    //     let mut reverse_bucket_index: usize = 0;

    //     let mut best_distance = cutoff;
    //     let mut best_meet_node: Option<usize> = None;

    //     // frontier size tracking
    //     let mut forward_pending: usize = 1;
    //     let mut reverse_pending: usize = 1;

    //     loop {
    //         let mut made_progress = false;

    //         // decide which side to expand first
    //         let expand_forward_first = forward_pending <= reverse_pending;

    //         if expand_forward_first {
    //             // ---------- FORWARD ----------
    //             if forward_layer < best_distance {
    //                 let next_forward_node = loop {
    //                     if let Some(node) = self.forward_buckets[forward_bucket_index].pop() {
    //                         forward_pending -= 1;
    //                         break Some(node);
    //                     }
    //                     forward_layer += 1;
    //                     if forward_layer >= best_distance {
    //                         break None;
    //                     }
    //                     forward_bucket_index = (forward_bucket_index + 1) & MAX_WEIGHT;
    //                 };

    //                 if let Some(current_node) = next_forward_node {
    //                     if self.forward_distance[current_node] != forward_layer {
    //                         continue;
    //                     }
    //                     made_progress = true;
    //                     let current_distance = self.forward_distance[current_node];
    //                     let forward_cap = best_distance.saturating_sub(reverse_layer);

    //                     for &(neighbor, weight_index) in &self.outbound[current_node] {
    //                         let weight = weights[weight_index];
    //                         let new_distance = current_distance + weight;

    //                         if new_distance < self.forward_distance[neighbor]
    //                             && new_distance < forward_cap
    //                             && new_distance < cutoff
    //                         {
    //                             self.forward_distance[neighbor] = new_distance;
    //                             self.forward_predecessor[neighbor] = current_node as u32;
    //                             self.forward_buckets[(new_distance as usize) & MAX_WEIGHT]
    //                                 .push(neighbor);
    //                             forward_pending += 1;
    //                         }
    //                     }

    //                     if self.reverse_distance[current_node] != u32::MAX {
    //                         let candidate = current_distance + self.reverse_distance[current_node];
    //                         if candidate < best_distance {
    //                             best_distance = candidate;
    //                             best_meet_node = Some(current_node);
    //                         }
    //                     }
    //                 }
    //             }

    //             // ---------- REVERSE ----------
    //             if reverse_layer < best_distance {
    //                 let next_reverse_node = loop {
    //                     if let Some(node) = self.reverse_buckets[reverse_bucket_index].pop() {
    //                         reverse_pending -= 1;
    //                         break Some(node);
    //                     }
    //                     reverse_layer += 1;
    //                     if reverse_layer >= best_distance {
    //                         break None;
    //                     }
    //                     reverse_bucket_index = (reverse_bucket_index + 1) & MAX_WEIGHT;
    //                 };

    //                 if let Some(current_node) = next_reverse_node {
    //                     if self.reverse_distance[current_node] != reverse_layer {
    //                         continue;
    //                     }
    //                     made_progress = true;
    //                     let current_distance = self.reverse_distance[current_node];
    //                     let reverse_cap = best_distance.saturating_sub(forward_layer);

    //                     for &(neighbor, weight_index) in &self.inbound[current_node] {
    //                         let weight = weights[weight_index];
    //                         let new_distance = current_distance + weight;

    //                         if new_distance < self.reverse_distance[neighbor]
    //                             && new_distance < reverse_cap
    //                             && new_distance < cutoff
    //                         {
    //                             self.reverse_distance[neighbor] = new_distance;
    //                             self.reverse_predecessor[neighbor] = current_node as u32;
    //                             self.reverse_buckets[(new_distance as usize) & MAX_WEIGHT]
    //                                 .push(neighbor);
    //                             reverse_pending += 1;
    //                         }
    //                     }

    //                     if self.forward_distance[current_node] != u32::MAX {
    //                         let candidate = current_distance + self.forward_distance[current_node];
    //                         if candidate < best_distance {
    //                             best_distance = candidate;
    //                             best_meet_node = Some(current_node);
    //                         }
    //                     }
    //                 }
    //             }
    //         } else {
    //             // ---------- REVERSE ----------
    //             if reverse_layer < best_distance {
    //                 let next_reverse_node = loop {
    //                     if let Some(node) = self.reverse_buckets[reverse_bucket_index].pop() {
    //                         reverse_pending -= 1;
    //                         break Some(node);
    //                     }
    //                     reverse_layer += 1;
    //                     if reverse_layer >= best_distance {
    //                         break None;
    //                     }
    //                     reverse_bucket_index = (reverse_bucket_index + 1) & MAX_WEIGHT;
    //                 };

    //                 if let Some(current_node) = next_reverse_node {
    //                     made_progress = true;
    //                     let current_distance = self.reverse_distance[current_node];
    //                     let reverse_cap = best_distance.saturating_sub(forward_layer);

    //                     for &(neighbor, weight_index) in &self.inbound[current_node] {
    //                         let weight = weights[weight_index];
    //                         let new_distance = current_distance + weight;

    //                         if new_distance < self.reverse_distance[neighbor]
    //                             && new_distance < reverse_cap
    //                             && new_distance < cutoff
    //                         {
    //                             self.reverse_distance[neighbor] = new_distance;
    //                             self.reverse_predecessor[neighbor] = current_node as u32;
    //                             self.reverse_buckets[(new_distance as usize) & MAX_WEIGHT]
    //                                 .push(neighbor);
    //                             reverse_pending += 1;
    //                         }
    //                     }

    //                     if self.forward_distance[current_node] != u32::MAX {
    //                         let candidate = current_distance + self.forward_distance[current_node];
    //                         if candidate < best_distance {
    //                             best_distance = candidate;
    //                             best_meet_node = Some(current_node);
    //                         }
    //                     }
    //                 }
    //             }

    //             // ---------- FORWARD ----------
    //             if forward_layer < best_distance {
    //                 let next_forward_node = loop {
    //                     if let Some(node) = self.forward_buckets[forward_bucket_index].pop() {
    //                         forward_pending -= 1;
    //                         break Some(node);
    //                     }
    //                     forward_layer += 1;
    //                     if forward_layer >= best_distance {
    //                         break None;
    //                     }
    //                     forward_bucket_index = (forward_bucket_index + 1) & MAX_WEIGHT;
    //                 };

    //                 if let Some(current_node) = next_forward_node {
    //                     made_progress = true;
    //                     let current_distance = self.forward_distance[current_node];
    //                     let forward_cap = best_distance.saturating_sub(reverse_layer);

    //                     for &(neighbor, weight_index) in &self.outbound[current_node] {
    //                         let weight = weights[weight_index];
    //                         let new_distance = current_distance + weight;

    //                         if new_distance < self.forward_distance[neighbor]
    //                             && new_distance < forward_cap
    //                             && new_distance < cutoff
    //                         {
    //                             self.forward_distance[neighbor] = new_distance;
    //                             self.forward_predecessor[neighbor] = current_node as u32;
    //                             self.forward_buckets[(new_distance as usize) & MAX_WEIGHT]
    //                                 .push(neighbor);
    //                             forward_pending += 1;
    //                         }
    //                     }

    //                     if self.reverse_distance[current_node] != u32::MAX {
    //                         let candidate = current_distance + self.reverse_distance[current_node];
    //                         if candidate < best_distance {
    //                             best_distance = candidate;
    //                             best_meet_node = Some(current_node);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         if !made_progress {
    //             break;
    //         }

    //         if let Some(_) = best_meet_node {
    //             if forward_layer + reverse_layer >= best_distance {
    //                 break;
    //             }
    //         }
    //     }

    //     best_meet_node.map(|m| (best_distance, m))
    // }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        let neighbors = self.exploration_data.index_to_neighbors.clone();
        let arc_key_to_weight_index = self.arc_key_to_weight_index.clone();
        let mut weights = self.weights.clone();

        let mut cutoffs_heap = self.generate_cutoff_heap(&pairs);
        let mut used_pairs = vec![false; pairs.len()];

        let mut best_pred_f = vec![u32::MAX; self.forward_predecessor.len()];
        let mut best_pred_b = vec![u32::MAX; self.reverse_predecessor.len()];
        let mut best_meet: usize = usize::MAX;

        // All terminals in each pair are paid for in advance so zero-weight
        // augment their inbound edges now...
        pairs.iter().for_each(|&(s, t)| {
            for &u in &neighbors[s] {
                weights[arc_key_to_weight_index[&(u, s)]] = 0;
            }
            for &u in &neighbors[t] {
                weights[arc_key_to_weight_index[&(u, t)]] = 0;
            }
        });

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
                    if let Some((w, meet)) =
                        self.dials_path_bidir_directed(&weights, s, t, best_weight)
                    {
                        best_index = i;
                        best_pair = Some((s, t));
                        best_weight = w;

                        best_pred_f.copy_from_slice(&self.forward_predecessor);
                        best_pred_b.copy_from_slice(&self.reverse_predecessor);
                        best_meet = meet;
                    }
                }

                if let Some(pair) = best_pair {
                    active_pairs.swap_remove(best_index);

                    if let Some(original_idx) = pairs.iter().position(|&p| p == pair) {
                        used_pairs[original_idx] = true;
                    }

                    let path = self.rebuild_path_bidir_from(
                        pair.0,
                        pair.1,
                        best_meet,
                        &best_pred_f,
                        &best_pred_b,
                    );
                    ordered_removables.extend(&path);

                    // Zero-weight augmentation to encourage shared paths.
                    // Once a node is settled it is paid for and all incoming edges are free.
                    path.iter().for_each(|&v| {
                        neighbors[v]
                            .iter()
                            .for_each(|&u| weights[arc_key_to_weight_index[&(u, v)]] = 0)
                    });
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
    use std::vec;

    use super::*;
    use rand::{Rng, SeedableRng, rngs::StdRng};

    // Leave this for debugging
    // #[test]
    // fn debug_directed_dials_super_root() {
    //     use petgraph::Direction;
    //     use petgraph::stable_graph::NodeIndex;

    //     let mut router = DialsBiDirDirectedRouter::new(None);
    //     let ed = &router.exploration_data;

    //     // ------------------------------------------------------------
    //     // Identify super-root
    //     // ------------------------------------------------------------
    //     let super_root_wp = 99999usize;
    //     let super_root_idx = *ed
    //         .waypoint_to_index
    //         .get(&super_root_wp)
    //         .expect("super_root missing from waypoint_to_index");

    //     println!("=== SUPER ROOT DEBUG ===");
    //     println!("super_root_idx = {}", super_root_idx);

    //     let graph = &ed.ref_graph;

    //     println!(
    //         "ref_graph outgoing(super_root) = {}",
    //         graph
    //             .neighbors_directed(NodeIndex::new(super_root_idx), Direction::Outgoing)
    //             .count()
    //     );
    //     println!(
    //         "ref_graph incoming(super_root) = {}",
    //         graph
    //             .neighbors_directed(NodeIndex::new(super_root_idx), Direction::Incoming)
    //             .count()
    //     );

    //     println!("Incoming arcs into super_root:");
    //     for n in graph.neighbors_directed(NodeIndex::new(super_root_idx), Direction::Incoming) {
    //         println!("  {} -> {}", n.index(), super_root_idx);
    //     }

    //     println!("Outgoing arcs from super_root:");
    //     for n in graph.neighbors_directed(NodeIndex::new(super_root_idx), Direction::Outgoing) {
    //         println!("  {} -> {}", super_root_idx, n.index());
    //     }

    //     // ------------------------------------------------------------
    //     // Build directed adjacency for Dials
    //     // ------------------------------------------------------------
    //     let num_nodes = ed.num_nodes;
    //     let mut outbound = vec![SmallVec::<[(usize, usize); 4]>::new(); num_nodes];
    //     let mut inbound = vec![SmallVec::<[(usize, usize); 4]>::new(); num_nodes];
    //     let mut arc_key_to_weight_index = RapidHashMap::<(usize, usize), usize>::default();
    //     let mut weights = Vec::<u32>::new();

    //     for tail in graph.node_indices() {
    //         for head in graph.neighbors_directed(tail, Direction::Outgoing) {
    //             let tail_idx = tail.index();
    //             let head_idx = head.index();

    //             let w = graph
    //                 .node_weight(head)
    //                 .expect("missing node weight for head");

    //             let w_idx = weights.len();
    //             weights.push(*w as u32);

    //             arc_key_to_weight_index.insert((tail_idx, head_idx), w_idx);
    //             outbound[tail_idx].push((head_idx, w_idx));
    //             inbound[head_idx].push((tail_idx, w_idx));
    //         }
    //     }

    //     // ------------------------------------------------------------
    //     // Print adjacency for node 455 and super_root
    //     // ------------------------------------------------------------
    //     let s = 455usize;
    //     let t = super_root_idx;

    //     println!("\n=== ADJACENCY CHECK ===");
    //     println!("outbound[{s}] = {:?}", outbound[s]);
    //     println!("inbound[{t}]  = {:?}", inbound[t]);

    //     // ------------------------------------------------------------
    //     // Run directed Dials with NO cutoff
    //     // ------------------------------------------------------------
    //     println!("\n=== RUNNING DIRECTED DIALS ===");

    //     let cutoff = u32::MAX;
    //     let res = router.dials_path_bidir_directed(&outbound, &inbound, &weights, s, t, cutoff);

    //     match res {
    //         Some((w, meet)) => {
    //             println!("Dials FOUND path {s} -> {t}");
    //             println!("  cost = {w}");
    //             println!("  meet = {meet}");

    //             println!("\nForward dist_f:");
    //             for (i, d) in router.dist_f.iter().enumerate() {
    //                 if *d != u32::MAX {
    //                     println!("  {i}: {d}");
    //                 }
    //             }

    //             println!("\nBackward dist_b:");
    //             for (i, d) in router.dist_b.iter().enumerate() {
    //                 if *d != u32::MAX {
    //                     println!("  {i}: {d}");
    //                 }
    //             }

    //             let path =
    //                 router.rebuild_path_bidir_from(s, t, meet, &router.pred_f, &router.pred_b);

    //             println!("\nReconstructed path indices: {:?}", path);
    //         }

    //         None => {
    //             println!("Dials reports **NO PATH** {s} -> {t}");
    //             println!("\nForward dist_f (reachable nodes):");
    //             for (i, d) in router.dist_f.iter().enumerate() {
    //                 if *d != u32::MAX {
    //                     println!("  {i}: {d}");
    //                 }
    //             }

    //             println!("\nBackward dist_b (reachable nodes):");
    //             for (i, d) in router.dist_b.iter().enumerate() {
    //                 if *d != u32::MAX {
    //                     println!("  {i}: {d}");
    //                 }
    //             }
    //         }
    //     }

    //     println!("\n=== END DEBUG ===");
    // }

    #[test]
    fn test_pair_shortest_paths() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DialsBiDirDirectedRouter::new(None);

        let idx_to_wp = ed.index_to_waypoint.clone();
        let num_nodes = ed.num_nodes;

        let mut rng = StdRng::seed_from_u64(9999);
        let mut passed_test = true;
        let mut tests_processed = 0;
        let mut total_failures = 0;
        let num_tests = 2_000;
        let mut gap_greater_than_1_count = 0;

        let mut captured_super_root_test = false;

        for i in 0..num_tests {
            // // Test isolatation
            // if i != 1857 {
            //     continue;
            // }

            let s_idx = rng.random_range(0..num_nodes);
            // println!("i: {i}, s_idx: {s_idx}");
            let t_idx = rng.random_range(0..num_nodes);
            // println!("i: {i}, t_idx: {s_idx}");
            let s_wp = idx_to_wp[&s_idx];
            let t_wp = idx_to_wp[&t_idx];
            if s_wp == 99999 || s_idx == t_idx {
                continue;
            }
            if t_wp == 99999 {
                captured_super_root_test = true;
            }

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

        println!("Captured super root test: {}", captured_super_root_test);
        if !passed_test {
            println!("total failures: {} of {}", total_failures, tests_processed);
            println!("gap greater than 1 count: {}", gap_greater_than_1_count);
        }
        assert!(passed_test);
    }

    #[test]
    fn test_pairs_are_connected() {
        let ed = ExplorationData::load_from_json(None);

        let mut test_router = DialsBiDirDirectedRouter::new(None);

        let wp_pairs_vec = test_router.exploration_data.generate_pairs(50, true, None);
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

        let mut router = DialsBiDirDirectedRouter::new(None);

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

        let mut router = DialsBiDirDirectedRouter::new(None);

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

        let mut router = DialsBiDirDirectedRouter::new(None);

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
