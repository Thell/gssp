// common.rs

use std::{
    cmp::Reverse,
    collections::{BinaryHeap, HashMap},
    fmt,
};

use fast_paths::{FastGraph, InputGraph, Params, PathCalculator};
use indexmap::IndexMap;
use nohash_hasher::{BuildNoHashHasher, IntMap, IntSet};
use petgraph::{
    Direction,
    algo::{astar, tarjan_scc},
    graph::NodeIndex,
    prelude::StableDiGraph,
};
use rand::Rng;
use rapidhash::{RapidHashMap, RapidHashSet};
use smallvec::SmallVec;

#[derive(serde::Deserialize, Debug, Clone)]
pub struct Position {
    pub x: f64,
    pub z: f64,
    pub y: f64,
}

#[derive(serde::Deserialize)]
pub struct ExplorationNodeDataInternal {
    pub need_exploration_point: usize,
    pub is_base_town: bool,
    pub link_list: Vec<usize>,
    pub position: Position,

    #[serde(flatten)]
    pub extra: HashMap<String, serde_json::Value>,
}

#[derive(Debug, Clone)]
#[allow(unused)]
pub struct ExplorationNodeData {
    pub waypoint_key: usize,
    pub need_exploration_point: usize,
    pub is_base_town: bool,
    pub link_list: Vec<usize>,
    pub position: Position,
    pub extra: HashMap<String, serde_json::Value>,
}

pub struct ExplorationData {
    pub nodes: Vec<ExplorationNodeData>,
    base_town_indices: IntSet<usize>,
    pub num_nodes: usize,
    pub max_weight: usize,
    pub ref_graph: StableDiGraph<usize, usize>,
    pub index_to_neighbors: Vec<SmallVec<[usize; 4]>>,
    pub index_to_weighted_neighbors: Vec<SmallVec<[(usize, usize); 4]>>,
    pub waypoint_to_index: IntMap<usize, usize>,
    pub index_to_waypoint: IntMap<usize, usize>,
    pub index_to_weight: IntMap<usize, usize>,
    pub waypoint_to_weight: IntMap<usize, usize>,
    pub arc_key_to_index: HashMap<(usize, usize), usize>,
    pub arc_index_to_key: HashMap<usize, (usize, usize)>,
    pub arc_key_tail_adj_index: RapidHashMap<(usize, usize), usize>,
    pub rev_index_to_weighted_neighbors: Vec<SmallVec<[(usize, usize); 4]>>,
    pub rev_arc_key_tail_adj_index: RapidHashMap<(usize, usize), usize>,
    pub input_graph: InputGraph,
    pub fast_graph: FastGraph,
    pub calc: PathCalculator, // doesn't implement Clone or Debug so we have to make our own.
    pub dir_outbound: Vec<SmallVec<[(usize, usize); 4]>>,
    pub dir_inbound: Vec<SmallVec<[(usize, usize); 4]>>,
    pub dir_weights: Vec<u32>,
    pub dir_arc_key_to_weight_index: RapidHashMap<(usize, usize), usize>,
}

impl fmt::Debug for ExplorationData {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ExplorationData")
            .field("nodes", &self.nodes)
            .field("base_town_indices", &self.base_town_indices)
            .field("num_nodes", &self.num_nodes)
            .field("max_weight", &self.max_weight)
            .field("ref_graph", &self.ref_graph)
            .field("index_to_neighbors", &self.index_to_neighbors)
            .field(
                "index_to_weighted_neighbors",
                &self.index_to_weighted_neighbors,
            )
            .field("waypoint_to_index", &self.waypoint_to_index)
            .field("index_to_waypoint", &self.index_to_waypoint)
            .field("index_to_weight", &self.index_to_weight)
            .field("waypoint_to_weight", &self.waypoint_to_weight)
            .field("arc_key_to_index", &self.arc_key_to_index)
            .field("arc_index_to_key", &self.arc_index_to_key)
            .field("arc_key_tail_adj_index", &self.arc_key_tail_adj_index)
            .field(
                "rev_index_to_weighted_neighbors",
                &self.index_to_weighted_neighbors,
            )
            .field(
                "rev_arc_key_tail_adj_index",
                &self.rev_arc_key_tail_adj_index,
            )
            .field("input_graph", &self.input_graph)
            .field("fast_graph", &self.fast_graph)
            .field("calc", &"PathCalculator(...)")
            .field("dir_outbound", &self.dir_outbound)
            .field("dir_inbound", &self.dir_inbound)
            .field("dir_weights", &self.dir_weights)
            .field(
                "dir_arc_key_to_weight_index",
                &self.dir_arc_key_to_weight_index,
            )
            .finish()
    }
}

impl Clone for ExplorationData {
    fn clone(&self) -> Self {
        let cloned_fast_graph = self.fast_graph.clone();
        Self {
            nodes: self.nodes.clone(),
            base_town_indices: self.base_town_indices.clone(),
            num_nodes: self.num_nodes,
            max_weight: self.max_weight,
            ref_graph: self.ref_graph.clone(),
            index_to_neighbors: self.index_to_neighbors.clone(),
            index_to_weighted_neighbors: self.index_to_weighted_neighbors.clone(),
            waypoint_to_index: self.waypoint_to_index.clone(),
            index_to_waypoint: self.index_to_waypoint.clone(),
            index_to_weight: self.index_to_weight.clone(),
            waypoint_to_weight: self.waypoint_to_weight.clone(),
            arc_key_to_index: self.arc_key_to_index.clone(),
            arc_index_to_key: self.arc_index_to_key.clone(),
            arc_key_tail_adj_index: self.arc_key_tail_adj_index.clone(),
            rev_index_to_weighted_neighbors: self.index_to_weighted_neighbors.clone(),
            rev_arc_key_tail_adj_index: self.rev_arc_key_tail_adj_index.clone(),
            input_graph: self.input_graph.clone(),
            fast_graph: cloned_fast_graph.clone(),
            calc: fast_paths::create_calculator(&cloned_fast_graph),
            dir_outbound: self.dir_outbound.clone(),
            dir_inbound: self.dir_inbound.clone(),
            dir_weights: self.dir_weights.clone(),
            dir_arc_key_to_weight_index: self.dir_arc_key_to_weight_index.clone(),
        }
    }
}

impl ExplorationData {
    pub fn load_from_json(path: Option<&str>) -> Self {
        // Default relative path inside the crate
        let rel = path.unwrap_or("data/clean_exploration.json");

        // Absolute path based on Cargo.toml location
        let abs = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);

        let raw =
            std::fs::read_to_string(&abs).unwrap_or_else(|_| panic!("missing JSON at {:?}", abs));

        let nodes_map: IndexMap<String, ExplorationNodeDataInternal> =
            serde_json::from_str(&raw).expect("invalid JSON");

        let mut nodes: IntMap<usize, ExplorationNodeData> = nodes_map
            .into_iter()
            .map(|(key_str, data)| {
                let waypoint_key = key_str.parse::<usize>().unwrap();
                let node_data = ExplorationNodeData {
                    waypoint_key,
                    need_exploration_point: data.need_exploration_point,
                    is_base_town: data.is_base_town,
                    link_list: data.link_list.clone(),
                    extra: data.extra,
                    position: data.position,
                };
                (waypoint_key, node_data)
            })
            .collect();

        // Recursively remove any invalid link_list entries and any nodes without a link_list
        let mut valid_node_ids = IntSet::from_iter(nodes.keys().copied());
        loop {
            for n in nodes.values_mut() {
                n.link_list.retain(|l| valid_node_ids.contains(l));
            }

            let mut removables = Vec::new();
            let tmp_nodes = nodes.clone();
            for (wp_key, n) in tmp_nodes {
                if n.link_list.is_empty() || !valid_node_ids.contains(&wp_key) {
                    removables.push(wp_key);
                }
            }
            removables.iter().for_each(|wp_key| {
                nodes.remove(wp_key);
                valid_node_ids.remove(wp_key);
            });
            if removables.is_empty() {
                break;
            } else {
                valid_node_ids = IntSet::from_iter(nodes.keys().copied());
            }
        }
        let mut nodes: Vec<ExplorationNodeData> = nodes.into_values().collect();

        // TESTING: Add super_terminal node
        nodes.push(ExplorationNodeData {
            waypoint_key: 99999,
            need_exploration_point: 0,
            is_base_town: true,
            link_list: vec![],
            extra: HashMap::new(),
            position: Position {
                x: 0.,
                y: 0.,
                z: 0.,
            },
        });
        nodes.sort_by_key(|n| n.waypoint_key);

        let num_nodes = nodes.len();
        let mut max_weight = 0;

        let mut ref_graph = StableDiGraph::<usize, usize>::with_capacity(num_nodes, num_nodes * 2);
        let mut index_to_neighbors = Vec::with_capacity(num_nodes);
        let mut index_to_weighted_neighbors = Vec::with_capacity(num_nodes);
        let mut waypoint_to_index =
            IntMap::with_capacity_and_hasher(num_nodes, BuildNoHashHasher::default());
        let mut index_to_waypoint =
            IntMap::with_capacity_and_hasher(num_nodes, BuildNoHashHasher::default());
        let mut index_to_weight =
            IntMap::with_capacity_and_hasher(num_nodes, BuildNoHashHasher::default());
        let mut waypoint_to_weight =
            IntMap::with_capacity_and_hasher(num_nodes, BuildNoHashHasher::default());
        let mut arc_key_to_index = HashMap::new();
        let mut arc_index_to_key = HashMap::new();
        let mut arc_key_tail_adj_index = RapidHashMap::default();

        // First pass: populate node data and mappings
        for node_data in nodes.iter() {
            let waypoint_key = node_data.waypoint_key;
            let idx = ref_graph.add_node(node_data.need_exploration_point).index();

            waypoint_to_index.insert(waypoint_key, idx);
            index_to_waypoint.insert(idx, waypoint_key);

            waypoint_to_weight.insert(waypoint_key, node_data.need_exploration_point);
            index_to_weight.insert(idx, node_data.need_exploration_point);

            max_weight = max_weight.max(node_data.need_exploration_point);
        }
        // Second pass: populate neighbors
        for node_data in nodes.iter() {
            let waypoint_key = node_data.waypoint_key;
            let idx = waypoint_to_index[&waypoint_key];
            let mut neighbors = SmallVec::<[usize; 4]>::with_capacity(node_data.link_list.len());
            let mut weighted_neighbors =
                SmallVec::<[(usize, usize); 4]>::with_capacity(node_data.link_list.len());
            neighbors.extend(
                node_data
                    .link_list
                    .iter()
                    .filter_map(|&i| waypoint_to_index.get(&i).copied()),
            );
            // weighted_neighbors should be [(neighbor_index, neighbor_weight), ...]
            weighted_neighbors.extend(node_data.link_list.iter().map(|&i| {
                let neighbor_idx = waypoint_to_index[&i];
                let neighbor_weight = index_to_weight[&neighbor_idx];
                (neighbor_idx, neighbor_weight)
            }));
            index_to_weighted_neighbors.push(weighted_neighbors);
            neighbors.sort_unstable();
            index_to_neighbors.insert(idx, neighbors);
        }
        // Sort weighted neighbors in ascending order
        for weighted_neighbors in index_to_weighted_neighbors.iter_mut() {
            weighted_neighbors.sort_unstable_by_key(|(w, _)| *w);
        }
        for (u_idx, weighted_neighbors) in index_to_weighted_neighbors.iter().enumerate() {
            for (pos, (v_idx, _)) in weighted_neighbors.iter().enumerate() {
                arc_key_tail_adj_index.insert((u_idx, *v_idx), pos);
            }
        }
        for (u_idx, weighted_neighbors) in index_to_weighted_neighbors.iter().enumerate() {
            for (pos, (v_idx, _)) in weighted_neighbors.iter().enumerate() {
                assert_eq!(
                    arc_key_tail_adj_index[&(u_idx, *v_idx)],
                    pos,
                    "Mismatch for ({u_idx}, {v_idx})"
                );
            }
        }

        let mut rev_index_to_weighted_neighbors =
            vec![SmallVec::<[(usize, usize); 4]>::new(); index_to_weighted_neighbors.len()];
        let mut rev_arc_key_tail_adj_index = RapidHashMap::<(usize, usize), usize>::default();
        for u in 0..index_to_weighted_neighbors.len() {
            for &(v, w) in &index_to_weighted_neighbors[u] {
                rev_index_to_weighted_neighbors[v].push((u, w));
            }
        }
        for (v_idx, rev_neighbors) in rev_index_to_weighted_neighbors.iter().enumerate() {
            for (pos, (u_idx, _)) in rev_neighbors.iter().enumerate() {
                // reverse edge is (v <- u)
                rev_arc_key_tail_adj_index.insert((v_idx, *u_idx), pos);
            }
        }

        // Third pass: populate edge data use head node weights
        for node_data in nodes.iter() {
            let u_wp = node_data.waypoint_key;
            let u_idx = waypoint_to_index[&u_wp];
            for &v_wp in &node_data.link_list {
                let v_idx = waypoint_to_index[&v_wp];
                let v_weight = index_to_weight[&v_idx];
                let edge_idx =
                    ref_graph.add_edge(NodeIndex::new(u_idx), NodeIndex::new(v_idx), v_weight);
                arc_key_to_index.insert((u_wp, v_wp), edge_idx.index());
                arc_index_to_key.insert(edge_idx.index(), (u_wp, v_wp));
            }
        }

        // Testing add edges for super root
        let super_root_index = waypoint_to_index[&99999];
        assert!(ref_graph.contains_node(NodeIndex::new(super_root_index)));
        let base_town_indices = nodes.iter().enumerate().filter_map(|(i, node_data)| {
            if node_data.is_base_town {
                Some(i)
            } else {
                None
            }
        });
        for idx in base_town_indices.clone() {
            let edge_idx =
                ref_graph.add_edge(NodeIndex::new(idx), NodeIndex::new(super_root_index), 0);
            arc_key_to_index.insert((idx, super_root_index), edge_idx.index());
        }
        let base_town_indices = IntSet::from_iter(base_town_indices);

        // NOTE: fast_paths does not allow zero weight edges.
        // Scaling by a weight factor >= max(w(i)) * ∑w(i) allows a nominal weight of 1 to be
        // the reduced 'zero weight' edge cost ensuring the results are correct.
        let weight_factor = ref_graph.edge_weights().sum::<usize>() * max_weight;
        let mut input_graph = InputGraph::new();
        for arc_idx in ref_graph.edge_indices() {
            if let Some((u_idx, v_idx)) = ref_graph.edge_endpoints(arc_idx) {
                let mut w = ref_graph.edge_weight(arc_idx).unwrap() * weight_factor;
                if w == 0 {
                    w = 1;
                }
                input_graph.add_edge(u_idx.index(), v_idx.index(), w);
            }
        }
        input_graph.freeze();

        // These params provide the fastest query time.
        let params = Params::new(0.1, 200, 200, 200); // default: 0.1, 500, 100, 500
        let fast_graph = fast_paths::prepare_with_params(&input_graph, &params);
        let calc = fast_paths::create_calculator(&fast_graph);

        // NOTE: Directed members for the Dial's BiDir Directed Router
        let mut dir_outbound = vec![SmallVec::<[(usize, usize); 4]>::new(); num_nodes];
        let mut dir_inbound = vec![SmallVec::<[(usize, usize); 4]>::new(); num_nodes];
        let mut dir_weights = Vec::<u32>::new();
        let mut dir_arc_key_to_weight_index = RapidHashMap::<(usize, usize), usize>::default();

        for tail in ref_graph.node_indices() {
            for head in ref_graph.neighbors_directed(tail, Direction::Outgoing) {
                let tail_idx = tail.index();
                let head_idx = head.index();

                // Node-weight model: cost = weight(head)
                let w = ref_graph.node_weight(head).unwrap();
                let w_idx = dir_weights.len();
                dir_weights.push(*w as u32);

                dir_outbound[tail_idx].push((head_idx, w_idx));
                dir_inbound[head_idx].push((tail_idx, w_idx));
                dir_arc_key_to_weight_index.insert((tail_idx, head_idx), w_idx);
            }
        }

        Self {
            nodes,
            base_town_indices,
            max_weight,
            num_nodes,
            ref_graph,
            index_to_neighbors,
            index_to_weighted_neighbors,
            waypoint_to_index,
            index_to_waypoint,
            index_to_weight,
            waypoint_to_weight,
            arc_key_to_index,
            arc_index_to_key,
            arc_key_tail_adj_index,
            rev_index_to_weighted_neighbors,
            rev_arc_key_tail_adj_index,
            input_graph,
            fast_graph,
            calc,
            dir_outbound,
            dir_inbound,
            dir_weights,
            dir_arc_key_to_weight_index,
        }
    }

    pub fn dijkstra_path(&self, start: usize, goal: usize) -> Option<(usize, Vec<usize>)> {
        let start_idx = petgraph::graph::NodeIndex::new(start);
        let goal_idx = petgraph::graph::NodeIndex::new(goal);

        astar(
            &self.ref_graph,
            start_idx,
            |finish| finish == goal_idx,
            |e| *e.weight(),
            |_| 0, // zero heuristic → pure Dijkstra
        )
        .map(|(cost, nodes)| (cost, nodes.into_iter().map(|n| n.index()).collect()))
    }

    pub fn generate_wp_pairs_seeded(
        &self,
        count: usize,
        allow_super_root: bool,
        min_cost: Option<u32>,
    ) -> Vec<(usize, usize)> {
        use rand::SeedableRng;
        use rand::rngs::StdRng;
        let mut rng = StdRng::seed_from_u64(37337);
        let mut out = Vec::with_capacity(count);
        let super_root_index = self.waypoint_to_index[&99999];

        while out.len() < count {
            let s_idx = rng.random_range(0..self.num_nodes);
            let t_idx = rng.random_range(0..self.num_nodes);
            if s_idx == t_idx || s_idx == super_root_index {
                continue;
            }
            if !allow_super_root && t_idx == super_root_index {
                continue;
            }

            if let Some((_, idx_path)) = self.dijkstra_path(s_idx, t_idx) {
                let wp_path = self.index_to_waypoint_many(&idx_path);
                let cost = self.waypoint_to_weight_many(&wp_path).iter().sum::<usize>();

                if min_cost.is_none_or(|m| cost >= m as usize) {
                    let s_wp = self.index_to_waypoint[&s_idx];
                    let t_wp = self.index_to_waypoint[&t_idx];
                    out.push((s_wp, t_wp));
                }
            }
        }

        out
    }

    pub fn generate_wp_pairs_random(
        &self,
        count: usize,
        allow_super_root: bool,
        min_cost: Option<u32>,
    ) -> Vec<(usize, usize)> {
        use rand::rngs::ThreadRng;
        let mut rng = ThreadRng::default();
        let mut out = Vec::with_capacity(count);
        let super_root_index = self.waypoint_to_index[&99999];

        let mut seen = RapidHashSet::default();
        while out.len() < count {
            let s_idx = rng.random_range(0..self.num_nodes);
            let t_idx = rng.random_range(0..self.num_nodes);
            if s_idx == t_idx || s_idx == super_root_index {
                continue;
            }
            if !allow_super_root && t_idx == super_root_index {
                continue;
            }
            if seen.contains(&(s_idx, t_idx)) {
                continue;
            }
            seen.insert((s_idx, t_idx));

            if let Some((_, idx_path)) = self.dijkstra_path(s_idx, t_idx) {
                let wp_path = self.index_to_waypoint_many(&idx_path);
                let cost = self.waypoint_to_weight_many(&wp_path).iter().sum::<usize>();

                if min_cost.is_none_or(|m| cost >= m as usize) {
                    let s_wp = self.index_to_waypoint[&s_idx];
                    let t_wp = self.index_to_waypoint[&t_idx];
                    out.push((s_wp, t_wp));
                }
            }
        }

        out
    }

    pub fn index_to_waypoint_many(&self, path: &[usize]) -> Vec<usize> {
        path.iter()
            .map(|&idx| self.index_to_waypoint[&idx])
            .collect()
    }

    pub fn index_to_weight_many(&self, indices: &[usize]) -> Vec<usize> {
        indices
            .iter()
            .map(|idx| self.index_to_weight[&idx])
            .collect()
    }

    pub fn waypoint_to_weight_many(&self, waypoints: &[usize]) -> Vec<usize> {
        waypoints
            .iter()
            .map(|wp| self.waypoint_to_weight[wp])
            .collect()
    }

    pub fn query_idx_distance(&mut self, start_idx: usize, goal_idx: usize) -> usize {
        if let Some(path) = self.calc.calc_path(&self.fast_graph, start_idx, goal_idx) {
            path.get_weight()
        } else {
            self.num_nodes * self.max_weight
        }
    }

    pub fn sort_by_distance(&mut self, wp_pairs: &mut [(usize, usize)]) {
        wp_pairs.sort_by_key(|(s, t)| self.query_idx_distance(*s, *t));
    }

    pub fn subgraph_stable(&self, nodes: &[usize]) -> StableDiGraph<usize, usize> {
        let nodes = IntSet::from_iter(nodes.iter().copied());
        let mut subgraph = self.ref_graph.clone();
        subgraph.retain_nodes(|_g, n| nodes.contains(&n.index()));
        subgraph
    }

    pub fn all_have_paths(&self, nodes: &[usize], pairs: &[(usize, usize)]) -> bool {
        let mut nodes = nodes.to_vec();
        for &(s, t) in pairs {
            nodes.push(s);
            nodes.push(t);
        }
        let subgraph = self.subgraph_stable(&nodes);
        let mut final_result = true;
        for (s, t) in pairs {
            let start_idx = NodeIndex::new(*s);
            let goal_idx = NodeIndex::new(*t);
            let result = astar(
                &subgraph,
                start_idx,
                |finish| finish == goal_idx,
                |e| *e.weight(),
                |_| 0, // zero heuristic → pure Dijkstra
            );
            if result.is_none() {
                println!(
                    "no path from {} to {}",
                    self.index_to_waypoint[s], self.index_to_waypoint[t]
                );
                final_result = false;
            }
        }
        final_result
    }

    pub fn generate_cutoff_heap(
        &mut self,
        pairs: &[(usize, usize)],
    ) -> BinaryHeap<Reverse<(usize, usize)>> {
        let mut cutoffs_heap = BinaryHeap::new();
        for (i, &(s, t)) in pairs.iter().enumerate() {
            let fp_weight = self.query_idx_distance(s, t);
            cutoffs_heap.push(Reverse((fp_weight, i)));
        }
        cutoffs_heap
    }
}

// MARK: - PDBatchGenerator
pub struct PDBatchGenerator {
    exploration_data: ExplorationData,

    settled_nodes: IntSet<usize>, // nodes
    paid_weight: Vec<u32>,        // weights
    connected_pairs: RapidHashSet<(usize, usize)>,
    terminal_to_root: IntMap<usize, usize>,
}

impl PDBatchGenerator {
    pub fn new(exploration_data: &ExplorationData) -> Self {
        let exploration_data = exploration_data.clone();
        let connected_pairs = RapidHashSet::default();
        let terminal_to_root = IntMap::default();
        let pd_x = IntSet::default();
        let pd_y = vec![0; exploration_data.ref_graph.node_count()];

        Self {
            exploration_data,
            settled_nodes: pd_x,
            paid_weight: pd_y,
            connected_pairs,
            terminal_to_root,
        }
    }

    /// Induce subgraph from reference graph using node indices.
    fn ref_subgraph_stable(&self, indices: &IntSet<usize>) -> StableDiGraph<(), usize> {
        self.exploration_data.ref_graph.filter_map(
            |node_idx, _| {
                if indices.contains(&node_idx.index()) {
                    Some(())
                } else {
                    None
                }
            },
            |_, edge_idx| Some(*edge_idx),
        )
    }

    /// Finds and returns nodes not in settlement with neighbors in settlement.
    fn find_frontier_nodes(&self, settlement: &IntSet<usize>) -> IntSet<usize> {
        let mut frontier = IntSet::with_capacity_and_hasher(
            self.exploration_data.ref_graph.node_count(),
            BuildNoHashHasher::default(),
        );
        frontier.extend(
            settlement
                .iter()
                .flat_map(|&v| &self.exploration_data.index_to_neighbors[v])
                .filter(|n| !settlement.contains(n)),
        );
        frontier
    }

    /// Returns true if any violated sets are found
    ///
    /// SAFETY: This function drives the PDBatchGenerator via side effects!
    /// - Mutates `violated` such that it contains all violated sets
    /// - Mutates `self.connected_pairs` such that it contains all connected pairs
    ///
    /// Requires:
    /// - exploration_data ensuring that if super root is present it is weakly connected
    ///   from all base towns (base_town -> super_root).
    /// - base_town_indices
    ///
    /// SAFETY: Since ref_graph's super_root is inbound connections only, it is assumed
    ///         that the super_root is always isolated. Therefore we need to utilize
    ///         the base_town_indices to check if a super terminal is in the current set
    ///         with a base town, meaning it connects to the super_root.
    fn update_violations(&mut self, violated: &mut IntSet<usize>) -> bool {
        let super_root_index = self.exploration_data.waypoint_to_index[&99999];

        let x = &self.settled_nodes;
        let subgraph = self.ref_subgraph_stable(x);

        let components: Vec<IntSet<usize>> = tarjan_scc(&subgraph)
            .into_iter()
            .map(|comp| comp.iter().map(|nidx| nidx.index()).collect())
            .collect();

        for cc in &components {
            // NOTE: PD Approximation is purely additive so we can safely avoid duplicated checks.
            let tmp_connected_pairs = self.connected_pairs.clone();
            let active_pairs = self
                .terminal_to_root
                .iter()
                .filter(|&(s, t)| !tmp_connected_pairs.contains(&(*s, *t)));

            for (s, t) in active_pairs {
                let terminal_in_cc = cc.contains(&s);

                let root_in_cc = if t == &super_root_index {
                    cc.intersection(&self.exploration_data.base_town_indices)
                        .next()
                        .is_some()
                } else {
                    cc.contains(&t)
                };

                if !terminal_in_cc && !root_in_cc {
                    continue;
                }
                if terminal_in_cc && root_in_cc {
                    self.connected_pairs.insert((*s, *t));
                } else {
                    violated.extend(cc.iter().cloned());
                    break;
                }
            }
        }

        !violated.is_empty()
    }

    /// Accumulate connected pairs of each tightening of violated pairs into batches.
    ///
    /// # Requires
    /// - super_root must not be a source node in any pair
    ///
    ///
    /// Returns a vector of batches.
    fn primal_dual_batch_generator(
        &mut self,
        pairs: &[(usize, usize)],
    ) -> Vec<SmallVec<[(usize, usize); 4]>> {
        let super_root_index = self.exploration_data.waypoint_to_index[&99999];

        // Initialize terminal_to_root mappings for violated pairs
        self.terminal_to_root.clear();
        for &(s, t) in pairs {
            assert!(
                s != super_root_index,
                "super root must not be a source node!"
            );
            self.terminal_to_root.insert(s, t);
        }

        // Initialize settlement with all terminals from pairs _excluding_ super root.
        self.settled_nodes.clear();
        self.settled_nodes
            .extend(pairs.iter().flat_map(|&(s, t)| [s, t]));
        self.settled_nodes.remove(&super_root_index);

        // Initialize paid weights where all terminals from pairs have pre-paid weight
        self.paid_weight = vec![0; self.exploration_data.ref_graph.node_count()];
        for &idx in self.settled_nodes.iter() {
            self.paid_weight[idx] = self.exploration_data.index_to_weight[&idx] as u32;
        }

        // Initialize connected pairs
        self.connected_pairs.clear();
        let mut previously_connected_pairs = self.connected_pairs.clone();

        let mut batches = Vec::new();
        let mut violated = IntSet::with_capacity_and_hasher(
            self.exploration_data.ref_graph.node_count(),
            BuildNoHashHasher::default(),
        );

        while self.update_violations(&mut violated) {
            let violated_frontier = self.find_frontier_nodes(&violated);
            for &v in violated_frontier.iter() {
                self.paid_weight[v] += 1;
                if self.paid_weight[v] >= self.exploration_data.index_to_weight[&v] as u32 {
                    self.settled_nodes.insert(v);
                }
            }
            violated.clear();

            if previously_connected_pairs.len() != self.connected_pairs.len() {
                let mut batch = SmallVec::new();
                for &(s, t) in self.connected_pairs.difference(&previously_connected_pairs) {
                    batch.push((s, t));
                }
                batch.sort();
                batches.push(batch);
                previously_connected_pairs = self.connected_pairs.clone();
            }
        }

        // Capture the last batch
        if previously_connected_pairs.len() != self.connected_pairs.len() {
            let mut batch = SmallVec::new();
            for &(s, t) in self.connected_pairs.difference(&previously_connected_pairs) {
                batch.push((s, t));
            }
            batch.sort();
            batches.push(batch);
        }

        batches
    }

    /// Generates batches of original pairs.
    ///
    /// Requires that:
    /// - super_root is not a source node in any pair.
    ///
    /// When pairs.len() ≤ batching_threshold, returns a single batch of all indices.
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
            self.primal_dual_batch_generator(pairs)
        }
    }

    /// Generates batches of original pair indices (0..pairs.len()).
    ///
    /// Requires that:
    /// - super_root is not a source node in any pair.
    ///
    /// When pairs.len() ≤ batching_threshold, returns a single batch of all indices.
    pub fn generate_pair_index_batches(
        &mut self,
        pairs: &[(usize, usize)],
        pair_index_to_pair_key: &IntMap<usize, (usize, usize)>,
        batching_threshold: usize,
    ) -> Vec<SmallVec<[usize; 4]>> {
        if pairs.len() <= batching_threshold {
            return vec![(0..pairs.len()).collect::<SmallVec<[usize; 4]>>()];
        }

        let pair_key_to_index: RapidHashMap<(usize, usize), usize> = pair_index_to_pair_key
            .iter()
            .map(|(&idx, &key)| (key, idx))
            .collect();

        self.primal_dual_batch_generator(pairs)
            .into_iter()
            .map(|batch| batch.iter().map(|key| pair_key_to_index[key]).collect())
            .collect()
    }

    /// Generates batches of original pair indices (0..pairs.len()).
    ///
    /// The batched pairs are those that went tight in the same iteration
    /// of the Node Weighted Primal-Dual approximation.
    ///
    /// Requires that:
    /// - `pair_index_to_pair_key` maps index → pair.
    ///
    /// When pairs.len() ≤ batching_threshold, returns a single batch of all indices.
    pub fn generate_pair_batches_with_indices<'a>(
        &self,
        pairs: &'a [(usize, usize)],
        batch_size: usize,
    ) -> impl Iterator<Item = Vec<((usize, usize), usize)>> + 'a {
        (0..pairs.len()).step_by(batch_size).map(move |start| {
            let end = (start + batch_size).min(pairs.len());
            (start..end)
                .map(|i| (pairs[i], i)) // pair + its stable index in `pairs`
                .collect()
        })
    }
}

pub fn canonicalize_pairs(pairs: &[(usize, usize)]) -> Vec<(usize, usize)> {
    pairs
        .iter()
        .map(|&(s, t)| if s <= t { (s, t) } else { (t, s) })
        .collect()
}
