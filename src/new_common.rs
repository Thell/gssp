// new_common.rs

use std::{
    cmp::Reverse,
    collections::{BinaryHeap, HashMap},
    fmt,
};

use fast_paths::{FastGraph, InputGraph, Params, PathCalculator};
use indexmap::IndexMap;
use nohash_hasher::{BuildNoHashHasher, IntMap, IntSet};
use petgraph::{Direction, algo::astar, graph::NodeIndex, prelude::StableDiGraph};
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
    pub need_exploration_point: u32,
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
    pub need_exploration_point: u32,
    pub is_base_town: bool,
    pub in_neighbors: Vec<usize>,
    pub out_neighbors: Vec<usize>,
    pub position: Position,
    pub extra: HashMap<String, serde_json::Value>,
}

pub struct ExplorationData {
    pub nodes: Vec<ExplorationNodeData>,
    pub num_nodes: usize,
    pub max_weight: u32,
    pub ref_graph: StableDiGraph<usize, usize>,
    pub index_to_waypoint: Vec<usize>,
    pub index_to_weight: Vec<u32>,
    pub waypoint_to_index: IntMap<usize, usize>,
    pub waypoint_to_weight: IntMap<usize, u32>,
    pub index_to_in_neighbors: Vec<SmallVec<[usize; 4]>>,
    pub index_to_in_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>>,
    pub index_to_out_neighbors: Vec<SmallVec<[usize; 4]>>,
    pub index_to_out_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>>,
    pub index_to_in_neighbors_pos: Vec<IntMap<usize, usize>>,
    pub input_graph: InputGraph,
    pub fast_graph: FastGraph,
    pub calc: PathCalculator, // doesn't implement Clone or Debug so we have to make our own.
}

impl fmt::Debug for ExplorationData {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ExplorationData")
            .field("nodes", &self.nodes)
            .field("num_nodes", &self.num_nodes)
            .field("max_weight", &self.max_weight)
            .field("ref_graph", &self.ref_graph)
            .field("index_to_waypoint", &self.index_to_waypoint)
            .field("index_to_weight", &self.index_to_weight)
            .field("waypoint_to_index", &self.waypoint_to_index)
            .field("waypoint_to_weight", &self.waypoint_to_weight)
            .field("index_to_in_neighbors", &self.index_to_in_neighbors)
            .field(
                "index_to_in_neighbors_weighted",
                &self.index_to_in_neighbors_weighted,
            )
            .field("index_to_out_neighbors", &self.index_to_out_neighbors)
            .field(
                "index_to_out_neighbors_weighted",
                &self.index_to_out_neighbors_weighted,
            )
            .field("index_to_in_neighbors_pos", &self.index_to_in_neighbors_pos)
            .field("input_graph", &self.input_graph)
            .field("fast_graph", &self.fast_graph)
            .field("calc", &"PathCalculator(...)")
            .finish()
    }
}

impl Clone for ExplorationData {
    /// Fastpaths doesn't implement Clone so we have to make our own.
    fn clone(&self) -> Self {
        let cloned_fast_graph = self.fast_graph.clone();
        Self {
            nodes: self.nodes.clone(),
            num_nodes: self.num_nodes,
            max_weight: self.max_weight,
            ref_graph: self.ref_graph.clone(),
            index_to_waypoint: self.index_to_waypoint.clone(),
            index_to_weight: self.index_to_weight.clone(),
            waypoint_to_index: self.waypoint_to_index.clone(),
            waypoint_to_weight: self.waypoint_to_weight.clone(),
            index_to_in_neighbors: self.index_to_in_neighbors.clone(),
            index_to_in_neighbors_weighted: self.index_to_in_neighbors_weighted.clone(),
            index_to_out_neighbors: self.index_to_out_neighbors.clone(),
            index_to_out_neighbors_weighted: self.index_to_out_neighbors_weighted.clone(),
            index_to_in_neighbors_pos: self.index_to_in_neighbors_pos.clone(),
            input_graph: self.input_graph.clone(),
            fast_graph: cloned_fast_graph.clone(),
            calc: fast_paths::create_calculator(&cloned_fast_graph),
        }
    }
}

impl ExplorationData {
    pub fn load_from_json(path: Option<&str>) -> Self {
        // ---- Prepare Exploration Data ----

        let rel = path.unwrap_or("data/clean_exploration.json");
        let abs = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
        let raw =
            std::fs::read_to_string(&abs).unwrap_or_else(|_| panic!("missing JSON at {:?}", abs));

        let nodes_map: IndexMap<String, ExplorationNodeDataInternal> =
            serde_json::from_str(&raw).expect("invalid JSON");

        let mut nodes: Vec<ExplorationNodeData> = nodes_map
            .into_iter()
            .map(|(key_str, data)| {
                let waypoint_key = key_str.parse::<usize>().unwrap();
                ExplorationNodeData {
                    waypoint_key,
                    need_exploration_point: data.need_exploration_point,
                    is_base_town: data.is_base_town,
                    in_neighbors: data.link_list.clone(),
                    out_neighbors: data.link_list,
                    extra: data.extra,
                    position: data.position,
                }
            })
            .collect();

        // Recursively remove any invalid link_list entries and any nodes without a link_list
        let mut valid_node_ids = IntSet::from_iter(nodes.iter().map(|n| n.waypoint_key));
        loop {
            for n in nodes.iter_mut() {
                n.in_neighbors.retain(|l| valid_node_ids.contains(l));
            }

            let mut removables = Vec::new();
            let tmp_nodes = nodes.clone();
            for n in tmp_nodes.iter() {
                if n.in_neighbors.is_empty() || !valid_node_ids.contains(&n.waypoint_key) {
                    removables.push(n);
                }
            }
            removables.iter().for_each(|n| {
                nodes.remove(n.waypoint_key);
                valid_node_ids.remove(&n.waypoint_key);
            });
            if removables.is_empty() {
                break;
            } else {
                valid_node_ids = IntSet::from_iter(nodes.iter().map(|n| n.waypoint_key));
            }
        }

        // Inject SUPER_ROOT node with in_neighbors entries for all base towns.
        let base_towns: Vec<_> = nodes.iter().filter(|n| n.is_base_town).collect();
        nodes.push(ExplorationNodeData {
            waypoint_key: 99999,
            need_exploration_point: 0,
            is_base_town: true,
            in_neighbors: base_towns.iter().map(|n| n.waypoint_key).collect(),
            out_neighbors: vec![],
            extra: HashMap::new(),
            position: Position {
                x: 0.,
                y: 0.,
                z: 0.,
            },
        });
        for node in nodes.iter_mut() {
            if node.is_base_town {
                node.out_neighbors.push(99999);
            }
        }

        // ---- Build Reference Graph ----
        let num_nodes = nodes.len();
        let mut ref_graph = StableDiGraph::<usize, usize>::with_capacity(num_nodes, num_nodes * 2);

        let mut max_weight = 0;
        let mut index_to_waypoint = Vec::new();
        let mut index_to_weight = Vec::new();
        let mut waypoint_to_index =
            IntMap::with_capacity_and_hasher(num_nodes, BuildNoHashHasher::default());
        let mut waypoint_to_weight =
            IntMap::with_capacity_and_hasher(num_nodes, BuildNoHashHasher::default());

        for node_data in nodes.iter() {
            let waypoint_key = node_data.waypoint_key;
            let idx = ref_graph
                .add_node(node_data.need_exploration_point as usize)
                .index();
            index_to_waypoint.insert(idx, waypoint_key);
            index_to_weight.insert(idx, node_data.need_exploration_point);
            waypoint_to_index.insert(waypoint_key, idx);
            waypoint_to_weight.insert(waypoint_key, node_data.need_exploration_point);
            max_weight = max_weight.max(node_data.need_exploration_point);
        }

        // Insert edges (tail -> head => head weight)
        // NOTE: All exploration links are bidirectional except and populated into both
        // in_neighbors and out_neighbors, except for the SUPER_ROOT node with in_neighbors only
        for node_data in nodes.iter() {
            let head_wp = node_data.waypoint_key;
            let head_idx = waypoint_to_index[&head_wp];
            let head_weight = waypoint_to_weight[&head_wp];
            for &tail_wp in &node_data.in_neighbors {
                let tail_idx = waypoint_to_index[&tail_wp];
                ref_graph.add_edge(
                    NodeIndex::new(tail_idx),
                    NodeIndex::new(head_idx),
                    head_weight as usize,
                );
            }
        }

        // Populate neighbor mappings
        let mut index_to_in_neighbors: Vec<SmallVec<[usize; 4]>> = Vec::with_capacity(num_nodes);
        let mut index_to_out_neighbors: Vec<SmallVec<[usize; 4]>> = Vec::with_capacity(num_nodes);
        let mut index_to_in_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>> =
            Vec::with_capacity(num_nodes);
        let mut index_to_out_neighbors_weighted: Vec<SmallVec<[(usize, u32); 4]>> =
            Vec::with_capacity(num_nodes);

        for node_idx in ref_graph.node_indices() {
            let mut in_neighbors: SmallVec<[usize; 4]> = ref_graph
                .neighbors_directed(node_idx, Direction::Incoming)
                .map(|n| n.index())
                .collect();
            let mut out_neighbors: SmallVec<[usize; 4]> = ref_graph
                .neighbors_directed(node_idx, Direction::Outgoing)
                .map(|n| n.index())
                .collect();

            // Sorted in ascending order by node weight
            // in_neighbors.sort_unstable();
            // out_neighbors.sort_unstable();
            in_neighbors.sort_by_key(|&i| index_to_weight[i]);
            out_neighbors.sort_by_key(|&i| index_to_weight[i]);

            // [(neighbor_index, neighbor_weight), ...]
            let in_neighbors_weighted: SmallVec<[(usize, u32); 4]> = in_neighbors
                .iter()
                .map(|&i| (i, index_to_weight[i] as u32))
                .collect();
            let out_neighbors_weighted: SmallVec<[(usize, u32); 4]> = out_neighbors
                .iter()
                .map(|&i| (i, index_to_weight[i] as u32))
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
        // When zero-weight augmentation is done, all inbound edge weights to v must be set to 0 to
        // encourage path sharing.
        // - From v's perspective set the inbound edge to v to weight 0 for each in_neighbor of v.
        //   Since you are at node v the weight of any incoming edge is the same as the weight of v
        //   itself.
        //   Therefore we need to update the outbound edges on all neighbors in the in_neighbors[v].
        // - From the neighbor's perspective set the outbound edge to v to weight 0.
        //
        // The index_to_in_neighbors_pos is used to find the position of v in the neighbors
        // out_neighbors / out_neighbors_weighted vectors and that position is the entry position
        // index in out_neighbors_weighted to update.
        //
        // ie:
        //   for v in path:
        //     pos_map = index_to_in_neighbors_pos[v]
        //     for n in index_to_in_neighbors_out_neighbor_pos_map[v]:
        //       v_pos = pos_map[&n]
        //       out_neighbors_weighted[n][v_pos] = 0
        //
        let mut index_to_in_neighbors_out_neighbor_pos_map: Vec<IntMap<usize, usize>> =
            Vec::with_capacity(num_nodes);

        for head in ref_graph.node_indices() {
            let mut pos_map = IntMap::<usize, usize>::default();
            for &tail in &index_to_in_neighbors[head.index()] {
                if let Some(pos) = index_to_out_neighbors[tail]
                    .iter()
                    .position(|&idx| idx == head.index())
                {
                    pos_map.insert(tail, pos);
                } else {
                    panic!("No pos found for head: {} tail: {}", head.index(), tail);
                }
            }
            index_to_in_neighbors_out_neighbor_pos_map.push(pos_map);
        }

        // ---- Fast Graph ----
        // NOTE: fast_paths does not allow zero weight edges.
        // Scaling by a weight factor >= max(w(i)) * ∑w(i) allows a nominal weight of 1 to be
        // the reduced 'zero weight' edge cost ensuring the results are correct.
        let weight_factor = ref_graph.edge_weights().sum::<usize>() * max_weight as usize;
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

        Self {
            nodes,
            max_weight,
            num_nodes,
            ref_graph,
            index_to_waypoint,
            index_to_weight,
            waypoint_to_index,
            waypoint_to_weight,
            index_to_in_neighbors,
            index_to_out_neighbors,
            index_to_in_neighbors_weighted,
            index_to_out_neighbors_weighted,
            index_to_in_neighbors_pos: index_to_in_neighbors_out_neighbor_pos_map,
            input_graph,
            fast_graph,
            calc,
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

    pub fn generate_pairs(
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
                let cost = self.waypoint_to_weight_many(&wp_path).iter().sum::<u32>();

                if min_cost.is_none_or(|m| cost >= m) {
                    let s_wp = self.index_to_waypoint[s_idx];
                    let t_wp = self.index_to_waypoint[t_idx];
                    out.push((s_wp, t_wp));
                }
            }
        }

        out
    }

    pub fn index_to_waypoint_many(&self, path: &[usize]) -> Vec<usize> {
        path.iter()
            .map(|&idx| self.index_to_waypoint[idx])
            .collect()
    }

    pub fn index_to_weight_many(&self, indices: &[usize]) -> Vec<u32> {
        indices
            .iter()
            .map(|&idx| self.index_to_weight[idx])
            .collect()
    }

    pub fn waypoint_to_weight_many(&self, waypoints: &[usize]) -> Vec<u32> {
        waypoints
            .iter()
            .map(|wp| self.waypoint_to_weight[wp])
            .collect()
    }

    pub fn query_idx_distance(&mut self, start_idx: usize, goal_idx: usize) -> u32 {
        if let Some(path) = self.calc.calc_path(&self.fast_graph, start_idx, goal_idx) {
            path.get_weight() as u32
        } else {
            self.num_nodes as u32 * self.max_weight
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
                    self.index_to_waypoint[*s], self.index_to_waypoint[*t]
                );
                final_result = false;
            }
        }
        final_result
    }

    pub fn generate_cutoff_heap(
        &mut self,
        pairs: &[(usize, usize)],
    ) -> BinaryHeap<Reverse<(u32, usize)>> {
        let mut cutoffs_heap = BinaryHeap::new();
        for (i, &(s, t)) in pairs.iter().enumerate() {
            let fp_weight = self.query_idx_distance(s, t);
            cutoffs_heap.push(Reverse((fp_weight, i)));
        }
        cutoffs_heap
    }
}

pub struct PDBatchGenerator {
    exploration_data: ExplorationData,

    pd_x: IntSet<usize>, // nodes
    pd_y: Vec<u32>,      // weights
    connected_pairs: RapidHashSet<(usize, usize)>,
    terminal_to_root: Vec<(usize, usize)>,
}

impl PDBatchGenerator {
    pub fn new(exploration_data: &ExplorationData) -> Self {
        let exploration_data = exploration_data.clone();
        let connected_pairs = RapidHashSet::default();
        let terminal_to_root = Vec::new();
        let pd_x = IntSet::default();
        let pd_y = vec![0; exploration_data.ref_graph.node_count()];

        Self {
            exploration_data,
            pd_x,
            pd_y,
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
                .flat_map(|&v| &self.exploration_data.index_to_out_neighbors[v])
                .filter(|n| !settlement.contains(n)),
        );
        frontier
    }

    /// Populate connected_pairs as frontier covers pairs
    fn find_connected_pairs(&mut self, violated: &mut IntSet<usize>) -> bool {
        use petgraph::algo::tarjan_scc;

        let subgraph = self.ref_subgraph_stable(&self.pd_x);
        let components: Vec<IntSet<usize>> = tarjan_scc(&subgraph)
            .into_iter()
            .map(|comp| comp.iter().map(|nidx| nidx.index()).collect())
            .collect();

        for cc in &components {
            let tmp_connected_pairs = self.connected_pairs.clone();
            let active_terminals = self
                .terminal_to_root
                .iter()
                .filter(|p| !tmp_connected_pairs.contains(&(p.0, p.1)));

            for (terminal, root) in active_terminals {
                let terminal_in_cc = cc.contains(&terminal);
                let root_in_cc = cc.contains(&root);

                if !terminal_in_cc && !root_in_cc {
                    continue;
                }
                if terminal_in_cc && root_in_cc {
                    self.connected_pairs.insert((*terminal, *root));
                } else {
                    violated.extend(cc.iter().cloned());
                    break;
                }
            }
        }

        !violated.is_empty()
    }

    // Accumulate newly connected pairs into batches
    pub fn primal_dual_batch_generator(
        &mut self,
        pairs: &[(usize, usize)],
    ) -> Vec<SmallVec<[(usize, usize); 4]>> {
        // NOTE: x must contain all terminals of the pairs being processed.
        self.pd_x.clear();
        self.pd_x.extend(pairs.iter().flat_map(|&(s, t)| [s, t]));
        self.pd_y = vec![0; self.exploration_data.ref_graph.node_count()];
        self.connected_pairs.clear();

        self.terminal_to_root.clear();
        for &(s, t) in pairs {
            // NOTE: Technically this will be terminal, root pairs in the NodeRouter project,
            // (where the roots would be base towns) instead of random terminals like we are
            // using for this project... so at least we should canonicalize terminal-to-root order
            if s > t {
                self.terminal_to_root.push((t, s));
                continue;
            }
            self.terminal_to_root.push((s, t));
        }

        let mut violated = IntSet::with_capacity_and_hasher(
            self.exploration_data.ref_graph.node_count(),
            BuildNoHashHasher::default(),
        );

        let mut batches = Vec::new();

        let mut previously_connected_pairs = self.connected_pairs.clone();
        while self.find_connected_pairs(&mut violated) {
            let violated_frontier = self.find_frontier_nodes(&violated);
            for &v in violated_frontier.iter() {
                self.pd_y[v] += 1;
                if self.pd_y[v] >= self.exploration_data.index_to_weight[v] {
                    self.pd_x.insert(v);
                }
            }
            violated.clear();

            if previously_connected_pairs.len() != self.connected_pairs.len() {
                let mut batch = SmallVec::new();
                for &(s, t) in self.connected_pairs.difference(&previously_connected_pairs) {
                    batch.push((s, t));
                }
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
            batches.push(batch);
        }

        batches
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
            self.primal_dual_batch_generator(pairs)
        }
    }

    /// Generates batches of original pair indices (0..pairs.len()).
    ///
    /// Requires that:
    /// - `pairs` is pre-canonicalized (min, max) order.
    /// - `pair_index_to_pair_key` maps index → canonical pair.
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
}

pub fn canonicalize_pairs(pairs: &[(usize, usize)]) -> Vec<(usize, usize)> {
    pairs
        .iter()
        .map(|&(s, t)| if s <= t { (s, t) } else { (t, s) })
        .collect()
}
