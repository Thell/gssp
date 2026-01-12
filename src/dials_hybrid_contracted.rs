// dials_hybrid_contracted.rs

/// Implementation of Bi-directional Dial's algorithm.
///
/// Base Reference reference graph details:
/// * Node weighted planar graph node weights in range 0..=3
/// * 947 nodes and 2149 edges
/// * 472 leaf nodes; 386 degree 2 to 4 nodes; 89 >= 5 degree nodes
/// * Bi-directional anti-parallel edges with head node weight as edge weight
///
/// Reduced reference graph has all leaf nodes removed.
/// Working graph has all non-terminal degree 2 nodes removed as well.
///
/// Key components:
/// * Bi-directional Dial's algorithm
/// * Batching via Primal-Dual algorithm
/// * Contraction Hierarchy cutoff generation
///
use std::{cmp::Reverse, vec};

use crate::new_common::{PDBatchGenerator, canonicalize_pairs};

use super::new_common::ExplorationData;
use fixedbitset::FixedBitSet;
use nohash_hasher::{IntMap, IntSet};
use petgraph::graph::Node;
use rapidhash::{HashMapExt, RapidHashMap};
use smallvec::SmallVec;

pub struct DialsBiDirHybridRouter {
    pub exploration_data: ExplorationData,

    // reference graph
    index_to_in_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>>,
    index_to_out_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>>,

    // reduced_index_to_in_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>>,
    // reduced_index_to_out_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>>,
    // reduced_index_to_in_neighbors_pos: Vec<IntMap<usize, usize>>,

    // PD generator
    batch_generator: PDBatchGenerator,

    // Dial's BiDir
    forward_data: Vec<(u32, u32)>, // (distance, predecessor)
    reverse_data: Vec<(u32, u32)>,
    // forward_buckets: [Vec<usize>; 4],
    // reverse_buckets: [Vec<usize>; 4],
    dials_touched_indices: FixedBitSet,
}

impl DialsBiDirHybridRouter {
    pub fn new(path: Option<&str>) -> Self {
        let ed = ExplorationData::load_from_json(path);

        // We need to keep both full and reduced maps since the single pair query is
        // done on the full graph and the batch query is done on the reduced graph.
        let index_to_in_neighbors_weighted = ed.index_to_in_neighbors_weighted.clone();
        let index_to_out_neighbors_weighted = ed.index_to_out_neighbors_weighted.clone();

        // let reduced_index_to_in_neighbors_weighted =
        //     ed.reduced_index_to_in_neighbors_weighted.clone();
        // let reduced_index_to_out_neighbors_weighted =
        //     ed.reduced_index_to_out_neighbors_weighted.clone();
        // let reduced_index_to_in_neighbors_pos = ed.reduced_index_to_in_neighbors_pos.clone();

        let batch_generator = PDBatchGenerator::new(&ed);

        let num_nodes = ed.num_nodes;

        DialsBiDirHybridRouter {
            exploration_data: ed,
            index_to_in_neighbors_weighted,
            index_to_out_neighbors_weighted,
            // reduced_index_to_in_neighbors_weighted,
            // reduced_index_to_out_neighbors_weighted,
            // reduced_index_to_in_neighbors_pos,
            batch_generator,
            forward_data: vec![(u32::MAX, u32::MAX); num_nodes],
            reverse_data: vec![(u32::MAX, u32::MAX); num_nodes],
            // forward_buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
            // reverse_buckets: std::array::from_fn(|_| Vec::with_capacity(32)),
            dials_touched_indices: FixedBitSet::with_capacity(num_nodes),
        }
    }

    /// Transforms original ref_graph index pairs to reduced_ref_graph index pairs
    /// by replacing all terminals in all pairs that are removed leaf nodes with their parent.
    ///
    /// NOTE: Retains original order.
    ///
    /// If transformed source == target then the pair is omitted.
    /// Transforms original ref_graph index pairs to reduced_ref_graph index pairs
    /// by replacing all terminals in all pairs that are removed leaf nodes with their parent.
    ///
    /// NOTE: Retains original order.
    ///
    /// If transformed source == target then the pair is omitted and if
    /// original source != orig target parent is captured for ordered_removables.
    fn transform_pairs_to_reduced_pairs(
        &self,
        pairs: &[(usize, usize)],
    ) -> (Vec<(usize, usize)>, Vec<usize>) {
        // We need to track any single hop pairs that are removed leaf nodes
        // for addition to the ordered_removables.
        let mut sibling_parents = Vec::new();
        let mut transformed_pairs: Vec<(usize, usize)> = Vec::new();
        let leaf_to_parent = &self.exploration_data.leaf_index_to_parent_index;
        for (orig_s, orig_t) in pairs {
            let trans_s = leaf_to_parent.get(orig_s).copied().unwrap_or(*orig_s);
            let trans_t = leaf_to_parent.get(orig_t).copied().unwrap_or(*orig_t);
            if trans_s != trans_t {
                transformed_pairs.push((trans_s, trans_t));
            } else if orig_s != orig_t {
                sibling_parents.push(trans_s);
            }
        }
        (transformed_pairs, sibling_parents)
    }

    /// Returns the path from `start_wp` to `goal_wp` using Bi-directional Dial's algorithm.
    ///
    /// NOTE: This single pair path finder uses the full ref_graph.
    pub fn query_wp(&mut self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
        let start_node = *self.exploration_data.waypoint_to_index.get(&start_wp)?;
        let goal_node = *self.exploration_data.waypoint_to_index.get(&goal_wp)?;

        let inbound_neighbors_weighted = self.index_to_in_neighbors_weighted.clone();
        let outbound_neighbors_weighted = self.index_to_out_neighbors_weighted.clone();
        let cutoff_distance = self.exploration_data.num_nodes as u32;

        if let Some((_, meet)) = self.dials_path_bidir(
            &inbound_neighbors_weighted,
            &outbound_neighbors_weighted,
            start_node,
            goal_node,
            cutoff_distance,
            None,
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
        inbound_neighbors_weighted: &[SmallVec<[(usize, u32); 4]>],
        outbound_neighbors_weighted: &[SmallVec<[(usize, u32); 4]>],
        start_node: usize,
        goal_node: usize,
        cutoff_distance: u32,
        max_weight: Option<usize>,
    ) -> Option<(u32, usize)> {
        let max_weight: usize = max_weight.unwrap_or(3);
        let bucket_count = max_weight + 1;
        let mut forward_buckets = vec![Vec::with_capacity(32); bucket_count];
        let mut reverse_buckets = vec![Vec::with_capacity(32); bucket_count];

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
        self.dials_touched_indices.clear();

        self.forward_data[start_node] = (0, u32::MAX);
        self.reverse_data[goal_node] = (0, u32::MAX);

        forward_buckets[0].push(start_node);
        reverse_buckets[0].push(goal_node);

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
                    if let Some(current_node) = forward_buckets[forward_bucket_index].pop() {
                        break Some(current_node);
                    }
                    forward_layer += 1;
                    if forward_layer >= best_distance {
                        break None;
                    }
                    // forward_bucket_index = (forward_bucket_index + 1) & max_weight;
                    forward_bucket_index = (forward_bucket_index + 1) % bucket_count;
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
                            // forward_buckets[(new_distance as usize) & max_weight].push(neighbor);
                            let bucket = (new_distance as usize) % bucket_count;
                            forward_buckets[bucket].push(neighbor);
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
                    if let Some(node) = reverse_buckets[reverse_bucket_index].pop() {
                        break Some(node);
                    }
                    reverse_layer += 1;
                    if reverse_layer >= best_distance {
                        break None;
                    }
                    // reverse_bucket_index = (reverse_bucket_index + 1) & max_weight;
                    reverse_bucket_index = (reverse_bucket_index + 1) % bucket_count;
                };

                if let Some(current_node) = next_reverse_node {
                    made_progress = true;
                    have_reverse = true;

                    let current_distance = self.reverse_data[current_node].0;

                    for &(neighbor, weight) in &inbound_neighbors_weighted[current_node] {
                        let new_distance = current_distance + weight as u32;
                        if new_distance < self.reverse_data[neighbor].0
                            && new_distance < best_distance
                        {
                            self.dials_touched_indices.insert(neighbor);
                            self.reverse_data[neighbor] = (new_distance, current_node as u32);
                            // reverse_buckets[(new_distance as usize) & max_weight].push(neighbor);
                            let bucket = (new_distance as usize) % bucket_count;
                            reverse_buckets[bucket].push(neighbor);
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

    /// Zero the weight of all inbound edges incident on `node` by
    /// updating the inbound view and the outbound view collections.
    #[inline(always)]
    fn zero_augment_weight(
        &self,
        node: usize,
        out_nbr_pos_maps: &[IntMap<usize, usize>],
        inbound_neighbors_weighted: &mut [SmallVec<[(usize, u32); 4]>],
        outbound_neighbors_weighted: &mut [SmallVec<[(usize, u32); 4]>],
    ) {
        let pos_map = &out_nbr_pos_maps[node];
        for (neighbor, weight) in inbound_neighbors_weighted[node].iter_mut() {
            // Zero inbound edge weight view (nbr → node)
            *weight = 0;

            // Zero outbound edge weight view (nbr → node)
            if let Some(idx) = pos_map.get(neighbor) {
                outbound_neighbors_weighted[*neighbor][*idx].1 = 0;
            } else {
                println!(
                    "neighbor not in pos_map: node: {node}, neighbor: {neighbor}, pos_map: {pos_map:?}"
                );
            }
        }
    }

    fn build_contracted_working_graph(
        &self,
        working_pairs: &[(usize, usize)],
    ) -> (
        Vec<SmallVec<[(usize, u32); 4]>>,
        Vec<SmallVec<[(usize, u32); 4]>>,
        Vec<IntMap<usize, usize>>,
        RapidHashMap<(usize, usize), SmallVec<[usize; 8]>>,
        usize,
    ) {
        use petgraph::prelude::*;
        use rapidhash::RapidHashMap;
        use smallvec::SmallVec;

        #[allow(non_snake_case)]
        let mut G = self.exploration_data.reduced_ref_graph.clone();
        let mut max_weight = 3;

        let mut terminals = IntSet::default();
        for &(s, t) in working_pairs {
            terminals.insert(s);
            terminals.insert(t);
        }

        let mut hyper_edge_payloads: RapidHashMap<EdgeIndex, SmallVec<[usize; 8]>> =
            RapidHashMap::default();

        loop {
            let degree_2_node_indexes = G
                .node_indices()
                .filter(|v_idx| {
                    let nbr_count = G.neighbors_directed(*v_idx, Direction::Incoming).count();
                    nbr_count == 2 && !terminals.contains(&v_idx.index())
                })
                .collect::<Vec<_>>();

            if degree_2_node_indexes.is_empty() {
                break;
            }

            for v_idx in degree_2_node_indexes {
                // node may have been removed already
                if !G.contains_node(v_idx) {
                    continue;
                }

                let nbrs = G
                    .neighbors_directed(v_idx, Direction::Incoming)
                    .collect::<Vec<_>>();
                assert!(nbrs.len() == 2);

                let u_idx = nbrs[0];
                let w_idx = nbrs[1];

                // left-to-right edges
                let edge_uv = G.find_edge(u_idx, v_idx).unwrap();
                let edge_vw = G.find_edge(v_idx, w_idx).unwrap();

                // right-to-left edges
                let edge_wv = G.find_edge(w_idx, v_idx).unwrap();
                let edge_vu = G.find_edge(v_idx, u_idx).unwrap();

                // left-to-right weights
                let uv_weight = *G.edge_weight(edge_uv).unwrap();
                let vw_weight = *G.edge_weight(edge_vw).unwrap();

                // right-to-left weights
                let wv_weight = *G.edge_weight(edge_wv).unwrap();
                let vu_weight = *G.edge_weight(edge_vu).unwrap();

                // left-to-right payloads (previously contracted nodes)
                let uv_payload = hyper_edge_payloads.remove(&edge_uv).unwrap_or_default();
                let vw_payload = hyper_edge_payloads.remove(&edge_vw).unwrap_or_default();

                // right-to-left payloads
                let wv_payload = hyper_edge_payloads.remove(&edge_wv).unwrap_or_default();
                let vu_payload = hyper_edge_payloads.remove(&edge_vu).unwrap_or_default();

                // At this point the hyper_edge entries have been removed from the hyper edges map
                // and there should be no entries in the hyper edges map for the removed node v_idx.
                G.remove_node(v_idx);

                // ---- Contraction ----
                // Combined edge weights
                let uw_weight = uv_weight + vw_weight;
                let wu_weight = wv_weight + vu_weight;

                // Combined edge payloads
                let mut uw_payload = uv_payload;
                uw_payload.extend(vw_payload);
                uw_payload.push(v_idx.index());

                let mut wu_payload = wv_payload;
                wu_payload.extend(vu_payload);
                wu_payload.push(v_idx.index());

                // If an existing edge for u -> w or u <- w already exists it may have lower cost.

                // Add or update u -> w
                if let Some(e) = G.find_edge(u_idx, w_idx) {
                    let ew = G.edge_weight_mut(e).unwrap();
                    if uw_weight < *ew {
                        *ew = uw_weight;
                        hyper_edge_payloads.insert(e, uw_payload);
                    }
                } else {
                    let e = G.add_edge(u_idx, w_idx, uw_weight);
                    hyper_edge_payloads.insert(e, uw_payload);
                    // NOTE: We need to track the max weight for the Dial's bucket count.
                    if uw_weight > max_weight {
                        max_weight = uw_weight;
                    }
                }

                // Add or update w -> u
                if let Some(e) = G.find_edge(w_idx, u_idx) {
                    let ew = G.edge_weight_mut(e).unwrap();
                    if wu_weight < *ew {
                        *ew = wu_weight;
                        hyper_edge_payloads.insert(e, wu_payload);
                    }
                } else {
                    let e = G.add_edge(w_idx, u_idx, wu_weight);
                    hyper_edge_payloads.insert(e, wu_payload);
                    // NOTE: We need to track the max weight for the Dial's bucket count.
                    if wu_weight > max_weight {
                        max_weight = wu_weight;
                    }
                }
            }
        }

        // ---- Rebuild neighbor mappings ----
        let ref_graph = &self.exploration_data.ref_graph;
        let num_ref_graph_nodes = ref_graph.node_count();
        let leaf_index_to_parent_index = &self.exploration_data.leaf_index_to_parent_index;
        let ref_graph_index_to_weight = &self.exploration_data.index_to_weight;

        let mut index_to_in_neighbors: Vec<SmallVec<[usize; 4]>> =
            Vec::with_capacity(num_ref_graph_nodes);
        let mut index_to_out_neighbors: Vec<SmallVec<[usize; 4]>> =
            Vec::with_capacity(num_ref_graph_nodes);
        let mut index_to_in_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>> =
            Vec::with_capacity(num_ref_graph_nodes);
        let mut index_to_out_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>> =
            Vec::with_capacity(num_ref_graph_nodes);

        for node_idx in ref_graph.node_indices() {
            // node may have been removed already
            let is_removed_leaf = leaf_index_to_parent_index.contains_key(&node_idx.index());
            let is_contracted = !G.contains_node(node_idx);

            let mut in_neighbors: SmallVec<[usize; 4]> = if is_removed_leaf || is_contracted {
                SmallVec::new()
            } else {
                G.neighbors_directed(node_idx, Direction::Incoming)
                    .map(|n| n.index())
                    .collect()
            };
            let mut out_neighbors: SmallVec<[usize; 4]> = if is_removed_leaf || is_contracted {
                SmallVec::new()
            } else {
                G.neighbors_directed(node_idx, Direction::Outgoing)
                    .map(|n| n.index())
                    .collect()
            };

            // Sorted in ascending order by node weight
            in_neighbors.sort_by_key(|&i| ref_graph_index_to_weight[i]);
            out_neighbors.sort_by_key(|&i| ref_graph_index_to_weight[i]);

            // We need to populate these with the edge weights
            // [(neighbor_index, neighbor_weight), ...]
            let in_neighbors_weighted: SmallVec<[(usize, u32); 4]> = in_neighbors
                .iter()
                .map(|&i| {
                    let in_edge = G.find_edge(NodeIndex::new(i), node_idx).unwrap();
                    (i, G[in_edge] as u32)
                })
                .collect();
            let out_neighbors_weighted: SmallVec<[(usize, u32); 4]> = out_neighbors
                .iter()
                .map(|&i| {
                    let out_edge = G.find_edge(node_idx, NodeIndex::new(i)).unwrap();
                    (i, G[out_edge] as u32)
                })
                .collect();

            index_to_in_neighbors.push(in_neighbors);
            index_to_out_neighbors.push(out_neighbors);
            index_to_in_neighbors_weighted.push(in_neighbors_weighted);
            index_to_out_neighbors_weighted.push(out_neighbors_weighted);
        }

        // NOTE: When doing bidir Dial's for paths the forward and reverse paths are built separately.
        // - forward is built using the out_neighbors / out_neighbors_weighted.
        // - reverse is built using the in_neighbors / in_neighbors_weighted.
        //
        // Refer to the comments in the ref_graph section for more details.
        let mut index_to_in_neighbors_out_neighbor_pos_map: Vec<IntMap<usize, usize>> =
            Vec::with_capacity(num_ref_graph_nodes);

        for head_index in 0..num_ref_graph_nodes {
            // node may have been removed already
            let is_removed_leaf = leaf_index_to_parent_index.contains_key(&head_index);
            let is_contracted = !G.contains_node(NodeIndex::new(head_index));

            let pos_map: IntMap<usize, usize> = if is_removed_leaf || is_contracted {
                IntMap::default()
            } else {
                let mut pos_map = IntMap::<usize, usize>::default();
                for &tail in &index_to_in_neighbors[head_index] {
                    if let Some(pos) = index_to_out_neighbors[tail]
                        .iter()
                        .position(|&idx| idx == head_index)
                    {
                        pos_map.insert(tail, pos);
                    } else {
                        panic!("No pos found in head: {} for tail: {}", head_index, tail);
                    }
                }
                pos_map
            };
            index_to_in_neighbors_out_neighbor_pos_map.push(pos_map);
        }

        // Convert hyper_edge_payloads to a (usize, usize) hashmap
        let mut hyper_edges: RapidHashMap<(usize, usize), SmallVec<[usize; 8]>> =
            RapidHashMap::with_capacity(hyper_edge_payloads.len());
        for (edge_idx, payload) in hyper_edge_payloads {
            let (u, v) = G.edge_endpoints(edge_idx).unwrap();
            let payload = payload.iter().copied().collect();
            hyper_edges.insert((u.index(), v.index()), payload);
        }

        (
            index_to_in_neighbors_weighted,
            index_to_out_neighbors_weighted,
            index_to_in_neighbors_out_neighbor_pos_map,
            hyper_edges,
            max_weight,
        )
    }

    fn expand_collapsed_nodes(
        &mut self,
        ordered_removables: &Vec<usize>,
        hyper_edges: &mut RapidHashMap<(usize, usize), SmallVec<[usize; 8]>>,
        sentinel_start: usize,
    ) -> Vec<usize> {
        let mut expanded_ordered_removables = Vec::with_capacity(ordered_removables.len());

        // Expand hyper-edges
        expanded_ordered_removables.push(ordered_removables[0]);
        for window in ordered_removables.windows(2) {
            let (u, v) = (window[0], window[1]);
            if let Some(contracted_nodes) = hyper_edges.get(&(u, v)) {
                expanded_ordered_removables.extend(contracted_nodes);
                expanded_ordered_removables.push(v);
            } else {
                expanded_ordered_removables.push(v);
            }
        }

        // // Debugging
        // let idx_2_wp = self.exploration_data.index_to_waypoint.clone();
        // let or_wp: Vec<usize> = ordered_removables
        //     .iter()
        //     .map(|&x| if x >= sentinel_start { x } else { idx_2_wp[x] })
        //     .collect();
        // println!("ordered_removables: {or_wp:?}");
        // let eor_wp: Vec<usize> = expanded_ordered_removables
        //     .iter()
        //     .map(|&x| if x >= sentinel_start { x } else { idx_2_wp[x] })
        //     .collect();
        // println!("expanded_ordered_removables: {eor_wp:?}");

        // Strip sentinels
        expanded_ordered_removables.retain(|&x| x < sentinel_start);
        expanded_ordered_removables
    }

    #[inline(always)]
    fn subtract_augment_weight(
        &self,
        node: usize,
        out_nbr_pos_maps: &[IntMap<usize, usize>],
        inbound_neighbors_weighted: &mut [SmallVec<[(usize, u32); 4]>],
        outbound_neighbors_weighted: &mut [SmallVec<[(usize, u32); 4]>],
    ) {
        let node_weight = self.exploration_data.index_to_weight[node] as u32;
        if node_weight == 0 {
            return; // no-op, avoids useless work
        }

        let pos_map = &out_nbr_pos_maps[node];

        for (neighbor, weight) in inbound_neighbors_weighted[node].iter_mut() {
            *weight = weight.saturating_sub(node_weight);

            if let Some(&idx) = pos_map.get(neighbor) {
                outbound_neighbors_weighted[*neighbor][idx].1 = outbound_neighbors_weighted
                    [*neighbor][idx]
                    .1
                    .saturating_sub(node_weight);
            }
        }
    }

    #[inline(always)]
    fn get_edge_weight(
        &self,
        tail: usize,
        head: usize,
        inbound_neighbors_weighted: &[SmallVec<[(usize, u32); 4]>],
    ) -> Option<u32> {
        inbound_neighbors_weighted[head]
            .iter()
            .find(|&&(nbr, _)| nbr == tail)
            .map(|&(_, w)| w)
    }

    #[inline(always)]
    fn set_edge_weight(
        &mut self,
        tail: usize,
        head: usize,
        new_weight: u32,
        out_nbr_pos_maps: &[IntMap<usize, usize>],
        inbound_neighbors_weighted: &mut [SmallVec<[(usize, u32); 4]>],
        outbound_neighbors_weighted: &mut [SmallVec<[(usize, u32); 4]>],
    ) {
        let pos_map = &out_nbr_pos_maps[head];
        if let Some(&idx) = pos_map.get(&tail) {
            outbound_neighbors_weighted[tail][idx].1 = new_weight;
        }

        for (nbr, w) in inbound_neighbors_weighted[head].iter_mut() {
            if *nbr == tail {
                *w = new_weight;
                return;
            }
        }
    }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        const SENTINEL_START: usize = 10_000;
        let mut sentinel = SENTINEL_START;

        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        // NOTE: Sorting pairs first by target then by source gives better approximations.
        let mut pairs = canonicalize_pairs(pairs);
        pairs.sort_by_key(|&(s, t)| (t, s));

        // Pair reduction...
        // NOTE: We need to mainting the original pairs for the deduplication step before returning.
        let (working_pairs, removables) = self.transform_pairs_to_reduced_pairs(&pairs);
        ordered_removables.extend(removables);

        // Contract degree 2 nodes
        // NOTE: This established the contracted working graph parameters.
        let (in_w, out_w, pos_maps, hyper, max_weight) =
            self.build_contracted_working_graph(&working_pairs);
        let out_neighbors_pos_maps = pos_maps;
        let mut hyper_edges = hyper;

        // zero-weight augmentation occurs in the two weighted collections,
        let mut inbound_neighbors_weighted = in_w;
        let mut outbound_neighbors_weighted = out_w;

        // // // Debugging
        // let dbg_idxs = vec![1750, 1755];
        // let dbg_idxs = dbg_idxs
        //     .iter()
        //     .map(|&x| self.exploration_data.waypoint_to_index[&x])
        //     .collect::<Vec<_>>();
        // println!("new max weight: {max_weight}");
        // let idx_2_wp = self.exploration_data.index_to_waypoint.clone();
        // let pairs_wp: Vec<(usize, usize)> = pairs
        //     .iter()
        //     .map(|&(s, t)| (idx_2_wp[s], idx_2_wp[t]))
        //     .collect();
        // println!("pairs: {pairs_wp:?}");
        // let working_pairs_wp: Vec<(usize, usize)> = working_pairs
        //     .iter()
        //     .map(|&(s, t)| (idx_2_wp[s], idx_2_wp[t]))
        //     .collect();
        // println!("working_pairs: {working_pairs_wp:?}");

        // println!("\nin_neighbors_weighted:");
        // for (head_idx, weighed_nbrs) in inbound_neighbors_weighted.iter().enumerate() {
        //     if dbg_idxs.contains(&head_idx) {
        //         println!("  head: {}", idx_2_wp[head_idx]);
        //         for (n, w) in weighed_nbrs {
        //             println!("    tail: {}: weight: {}", idx_2_wp[*n], w);
        //         }
        //     }
        // }
        // println!("\nout_neighbors_weighted:");
        // for (head_idx, weighed_nbrs) in outbound_neighbors_weighted.iter().enumerate() {
        //     if dbg_idxs.contains(&head_idx) {
        //         println!("  head: {}", idx_2_wp[head_idx]);
        //         for (n, w) in weighed_nbrs {
        //             println!("    tail: {}: weight: {}", idx_2_wp[*n], w);
        //         }
        //     }
        // }
        // println!("\npostion maps:");
        // for (head_idx, pos_map) in out_neighbors_pos_maps.iter().enumerate() {
        //     if dbg_idxs.contains(&head_idx) {
        //         println!("  head: {}", idx_2_wp[head_idx]);
        //         let tmp_wp_map = pos_map
        //             .iter()
        //             .map(|(n, p)| (idx_2_wp[*n], p))
        //             .collect::<Vec<_>>();
        //         println!("    pos_map: {tmp_wp_map:?}");
        //     }
        // }
        // println!("\nhyper_edges:");
        // for ((s, t), collapsed) in hyper_edges.iter() {
        //     if dbg_idxs.contains(s) || dbg_idxs.contains(t) {
        //         println!(
        //             "  ({}, {}): {:?}",
        //             idx_2_wp[*s],
        //             idx_2_wp[*t],
        //             self.exploration_data.index_to_waypoint_many(collapsed)
        //         );
        //     }
        // }

        let mut terminals = IntSet::default();
        for &(s, t) in working_pairs.iter() {
            terminals.insert(s);
            terminals.insert(t);
        }

        // All terminals of all pairs are paid for in advance with zero-weight augmentation
        //  augmentation for all incoming edges which must be updated in the neighbor's outbound
        //  and in the terminal's inbound edges.
        // working_pairs.iter().for_each(|pair| {
        //     for v in [pair.0, pair.1] {
        //         self.zero_augment_weight(
        //             v,
        //             &out_neighbors_pos_maps,
        //             &mut inbound_neighbors_weighted,
        //             &mut outbound_neighbors_weighted,
        //         );
        //     }
        // });
        working_pairs.iter().for_each(|&(s, t)| {
            self.subtract_augment_weight(
                s,
                &out_neighbors_pos_maps,
                &mut inbound_neighbors_weighted,
                &mut outbound_neighbors_weighted,
            );
            self.subtract_augment_weight(
                t,
                &out_neighbors_pos_maps,
                &mut inbound_neighbors_weighted,
                &mut outbound_neighbors_weighted,
            );
        });

        let mut cutoffs_heap = self
            .exploration_data
            .generate_cutoff_heap(&working_pairs, Some(true));
        let mut used_pairs = FixedBitSet::with_capacity(working_pairs.len());

        // Path rebuilding for the best pair of each round of augmentation.
        // SAFETY: Can not rely on struct's predecessor arrays as they are scratch space.
        let mut best_forward_data = vec![(u32::MAX, u32::MAX); self.forward_data.len()];
        let mut best_reverse_data = vec![(u32::MAX, u32::MAX); self.reverse_data.len()];
        let mut best_meet: usize = usize::MAX;

        // NOTE: Hybrid Variant A
        for batch in self
            .batch_generator
            .generate_pair_batches(&working_pairs, 50)
        {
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
                        &inbound_neighbors_weighted,
                        &outbound_neighbors_weighted,
                        s,
                        t,
                        best_weight,
                        Some(max_weight),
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

                    if let Some(original_idx) = working_pairs.iter().position(|&p| p == pair) {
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
                    sentinel += 1;
                    ordered_removables.push(sentinel);

                    // for v in path {
                    //     self.zero_augment_weight(
                    //         v,
                    //         &out_neighbors_pos_maps,
                    //         &mut inbound_neighbors_weighted,
                    //         &mut outbound_neighbors_weighted,
                    //     );
                    // }
                    for &v in &path {
                        if !terminals.contains(&v) {
                            self.subtract_augment_weight(
                                v,
                                &out_neighbors_pos_maps,
                                &mut inbound_neighbors_weighted,
                                &mut outbound_neighbors_weighted,
                            );
                        }
                    }

                    for window in path.windows(2) {
                        let u = window[0];
                        let v = window[1];

                        if let Some(payload) = hyper_edges.get(&(u, v)) {
                            let payload_sum: u32 = payload
                                .iter()
                                .map(|&i| self.exploration_data.index_to_weight[i] as u32)
                                .sum();

                            self.set_edge_weight(
                                u,
                                v,
                                0,
                                &out_neighbors_pos_maps,
                                &mut inbound_neighbors_weighted,
                                &mut outbound_neighbors_weighted,
                            );

                            if let Some(curr_rev) =
                                self.get_edge_weight(v, u, &inbound_neighbors_weighted)
                            {
                                self.set_edge_weight(
                                    v,
                                    u,
                                    curr_rev.saturating_sub(payload_sum),
                                    &out_neighbors_pos_maps,
                                    &mut inbound_neighbors_weighted,
                                    &mut outbound_neighbors_weighted,
                                );
                            }
                        }
                    }
                } else {
                    break;
                }
            }
        }

        // Expand hyper_edges contained within the ordered_removables
        ordered_removables =
            self.expand_collapsed_nodes(&mut ordered_removables, &mut hyper_edges, SENTINEL_START);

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
        let mut ed = ExplorationData::load_from_json(None);

        let mut router = DialsBiDirHybridRouter::new(None);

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
            let dijkstra_path = ed.dijkstra_path(s_idx, t_idx, Some(false));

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
    fn test_pair_shortest_paths_gssp() {
        let mut ed = ExplorationData::load_from_json(None);

        let mut router = DialsBiDirHybridRouter::new(None);

        let mut passed_test = true;
        let mut tests_processed = 0;
        let mut total_failures = 0;
        let mut gap_greater_than_1_count = 0;

        let num_tests = 2_000;
        let wp_pairs_vec = ed.generate_wp_pairs_seeded(num_tests, false, None);

        // let wp_pair = vec![(1677,1750)];
        // for (i, &(s_wp, t_wp)) in wp_pair.iter().enumerate() {
        for (i, &(s_wp, t_wp)) in wp_pairs_vec.iter().enumerate() {
            let s_idx = ed.waypoint_to_index[&s_wp];
            let t_idx = ed.waypoint_to_index[&t_wp];

            // // Test isolatation
            // if i != 1 {
            //     continue;
            // }
            tests_processed += 1;

            let mut router_idx_path = router.greedy_shortest_shared_paths(&vec![(s_idx, t_idx)]);
            router_idx_path.reverse();
            let mut router_path = vec![s_wp];
            router_path.extend(ed.index_to_waypoint_many(&router_idx_path));
            router_path.push(t_wp);
            let router_path = Some(router_path);

            let dijkstra_path = ed.dijkstra_path(s_idx, t_idx, Some(false));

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

        let wp_pairs_vec = test_router
            .exploration_data
            .generate_wp_pairs_seeded(5, false, Some(1));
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
