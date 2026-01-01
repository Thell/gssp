// dials.rs

// NOTE: This files active version of the Dial's algorithm as of the commit
// is setup as _undirected_ so when implementing the bidirectional Dial's
// to work in a directed sense the commented out bidir path function will likely
// need to be used if SUPER_ROOT is present... this is a TODO

/// Implementation of the Dial's algorithm.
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
use std::cmp::Reverse;
use std::collections::BinaryHeap;

use super::common::ExplorationData;
use nohash_hasher::{BuildNoHashHasher, IntSet};
use petgraph::algo::tarjan_scc;
use petgraph::prelude::StableDiGraph;
use rapidhash::{RapidHashMap, RapidHashSet};
use smallvec::SmallVec;

use std::cmp::Ordering;

fn build_reverse_adjacency(
    adjacency: &[SmallVec<[(usize, usize); 4]>],
) -> Vec<SmallVec<[(usize, usize); 4]>> {
    let n = adjacency.len();
    let mut rev = vec![SmallVec::<[(usize, usize); 4]>::new(); n];

    for u in 0..n {
        for &(v, w) in &adjacency[u] {
            // reverse edge: v <- u with the SAME weight w
            rev[v].push((u, w));
        }
    }

    rev
}

#[derive(Copy, Clone, Eq, PartialEq)]
struct State {
    dist: u32,
    node: usize,
}

impl Ord for State {
    fn cmp(&self, other: &Self) -> Ordering {
        // reverse for min-heap
        other
            .dist
            .cmp(&self.dist)
            .then_with(|| self.node.cmp(&other.node))
    }
}

impl PartialOrd for State {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub fn bidir_dijkstra(
    adjacency: &[SmallVec<[(usize, usize); 4]>],
    start: usize,
    goal: usize,
    cutoff: u32,
    pred_f: &mut [u32],
    pred_b: &mut [u32],
) -> Option<(u32, usize)> {
    let n = adjacency.len();
    if start >= n || goal >= n {
        return None;
    }
    if start == goal {
        return Some((0, start));
    }

    // ------------------------------------------------------------
    // Build reverse adjacency (same weights as forward edges)
    // ------------------------------------------------------------
    let mut rev = vec![SmallVec::<[(usize, usize); 4]>::new(); n];
    for u in 0..n {
        for &(v, w) in &adjacency[u] {
            rev[v].push((u, w));
        }
    }

    // ------------------------------------------------------------
    // Distances + PQs + preds
    // ------------------------------------------------------------
    let mut dist_f = vec![u32::MAX; n];
    let mut dist_b = vec![u32::MAX; n];

    let mut pq_f = BinaryHeap::new();
    let mut pq_b = BinaryHeap::new();

    dist_f[start] = 0;
    dist_b[goal] = 0;

    pred_f.fill(u32::MAX);
    pred_b.fill(u32::MAX);

    pq_f.push(State {
        dist: 0,
        node: start,
    });
    pq_b.push(State {
        dist: 0,
        node: goal,
    });

    let mut best = cutoff;
    let mut meet_node = None;

    // ------------------------------------------------------------
    // Main loop
    // ------------------------------------------------------------
    loop {
        let mut progressed = false;

        // ---------- FORWARD ----------
        if let Some(State { dist: df, node: u }) = pq_f.pop() {
            if df == dist_f[u] && df < best {
                progressed = true;

                // meet check
                if dist_b[u] != u32::MAX {
                    let cand = df + dist_b[u];
                    if cand < best {
                        best = cand;
                        meet_node = Some(u);
                    }
                }

                // relax forward edges
                for &(v, w) in &adjacency[u] {
                    let nd = df + w as u32;
                    if nd < dist_f[v] && nd <= cutoff {
                        dist_f[v] = nd;
                        pred_f[v] = u as u32;
                        pq_f.push(State { dist: nd, node: v });
                    }
                }
            }
        }

        // ---------- BACKWARD ----------
        if let Some(State { dist: db, node: u }) = pq_b.pop() {
            if db == dist_b[u] && db < best {
                progressed = true;

                // meet check
                if dist_f[u] != u32::MAX {
                    let cand = db + dist_f[u];
                    if cand < best {
                        best = cand;
                        meet_node = Some(u);
                    }
                }

                // relax REVERSE edges
                for &(v, w) in &rev[u] {
                    let nd = db + w as u32;
                    if nd < dist_b[v] && nd <= cutoff {
                        dist_b[v] = nd;
                        pred_b[v] = u as u32;
                        pq_b.push(State { dist: nd, node: v });
                    }
                }
            }
        }

        if !progressed {
            break;
        }

        // canonical stop condition
        if let (Some(&State { dist: df_min, .. }), Some(&State { dist: db_min, .. })) =
            (pq_f.peek(), pq_b.peek())
        {
            if df_min + db_min >= best {
                break;
            }
        }
    }

    meet_node.map(|m| (best, m))
}

pub trait InstrumentedGreedyDials {
    fn dials_log_pair_weights(
        &mut self,
        pairs: &[(usize, usize)],
        adj: &[SmallVec<[(usize, usize); 4]>],
    );
    fn dials_log_selected_pair(&self, pair: (usize, usize), weight: u32);
    fn dials_log_selected_path(&self, path: &[usize]);
    fn dials_log_augmented_edges(&self, path: &[usize]);
}

pub struct DialsRouter {
    pub exploration_data: ExplorationData,
    distances: Vec<u32>,
    predecessors: Vec<u32>,
    buckets: [Vec<usize>; 4],

    // bidirectional
    dist_f: Vec<u32>,
    dist_b: Vec<u32>,
    pred_f: Vec<u32>,
    pred_b: Vec<u32>,
    buckets_f: [Vec<usize>; 4],
    buckets_b: [Vec<usize>; 4],

    // PD generator
    connected_pairs: RapidHashSet<(usize, usize)>,
    terminal_to_root: Vec<(usize, usize)>,
    pd_x: IntSet<usize>,
    pd_y: Vec<usize>,
}

impl InstrumentedGreedyDials for DialsRouter {
    fn dials_log_pair_weights(
        &mut self,
        pairs: &[(usize, usize)],
        adj: &[SmallVec<[(usize, usize); 4]>],
    ) {
        println!("pair weights:");
        for &(s, t) in pairs {
            let cutoff = self.exploration_data.num_nodes as u32;
            if let Some(w) = self.dials_path(adj, s, t, cutoff) {
                println!("  ({s}, {t}) -> {}", w);
            } else {
                println!("  ({s}, {t}) -> None");
            }
        }
    }

    fn dials_log_selected_pair(&self, pair: (usize, usize), weight: u32) {
        println!("selected pair: {:?} with weight {}", pair, weight);
    }

    fn dials_log_selected_path(&self, path: &[usize]) {
        println!("selected path: {:?}", path);
    }

    fn dials_log_augmented_edges(&self, path: &[usize]) {
        println!("augmented edges:");
        for w in path.windows(2) {
            println!("  {} -> {}", w[0], w[1]);
        }
    }
}

impl DialsRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let num_nodes = exploration_data.num_nodes;

        let distances = vec![u32::MAX; num_nodes];
        let predecessors = vec![u32::MAX; num_nodes];
        let buckets: [Vec<usize>; 4] = std::array::from_fn(|_| Vec::with_capacity(32));

        let dist_f = vec![u32::MAX; num_nodes];
        let dist_b = vec![u32::MAX; num_nodes];
        let pred_f = vec![u32::MAX; num_nodes];
        let pred_b = vec![u32::MAX; num_nodes];
        let buckets_f: [Vec<usize>; 4] = std::array::from_fn(|_| Vec::with_capacity(32));
        let buckets_b: [Vec<usize>; 4] = std::array::from_fn(|_| Vec::with_capacity(32));

        let connected_pairs = RapidHashSet::default();
        let terminal_to_root = Vec::new();
        let pd_x = IntSet::default();
        let pd_y = vec![0; exploration_data.ref_graph.node_count()];

        DialsRouter {
            exploration_data,
            distances,
            predecessors,
            buckets,
            dist_f,
            dist_b,
            pred_f,
            pred_b,
            buckets_f,
            buckets_b,
            connected_pairs,
            terminal_to_root,
            pd_x,
            pd_y,
        }
    }

    // pub fn query_wp(&mut self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
    //     let start_idx = *self.exploration_data.waypoint_to_index.get(&start_wp)?;
    //     let goal_idx = *self.exploration_data.waypoint_to_index.get(&goal_wp)?;

    //     let cutoff = self.exploration_data.num_nodes as u32;
    //     let adj = self.exploration_data.index_to_weighted_neighbors.clone();

    //     if self.dials_path(&adj, start_idx, goal_idx, cutoff).is_some() {
    //         let path_indices = self.rebuild_path(start_idx, goal_idx);
    //         Some(self.exploration_data.index_to_waypoint_many(&path_indices))
    //     } else {
    //         None
    //     }
    // }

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
            let path_indices =
                self.rebuild_path_bidir(start_idx, goal_idx, meet, &self.pred_f, &self.pred_b);
            Some(self.exploration_data.index_to_waypoint_many(&path_indices))
        } else {
            None
        }
    }

    // // For debugging off by one in small number of random cases
    // pub fn dials_path_bidir(
    //     &mut self,
    //     adjacency: &[SmallVec<[(usize, usize); 4]>],
    //     start: usize,
    //     goal: usize,
    //     cutoff: u32,
    // ) -> Option<(u32, usize)> {
    //     const MAX_WEIGHT: usize = 3;

    //     println!("=== BiDir Debug: start={start}, goal={goal}, cutoff={cutoff} ===");

    //     if start >= self.dist_f.len() || goal >= self.dist_f.len() {
    //         println!("Invalid start/goal");
    //         return None;
    //     }

    //     self.dist_f.fill(u32::MAX);
    //     self.dist_b.fill(u32::MAX);
    //     self.pred_f.fill(u32::MAX);
    //     self.pred_b.fill(u32::MAX);
    //     for b in &mut self.buckets_f {
    //         b.clear();
    //     }
    //     for b in &mut self.buckets_b {
    //         b.clear();
    //     }

    //     self.dist_f[start] = 0;
    //     self.dist_b[goal] = 0;
    //     self.buckets_f[0].push(start);
    //     self.buckets_b[0].push(goal);

    //     let mut cur_f = 0u32;
    //     let mut cur_b = 0u32;
    //     let mut idx_f = 0usize;
    //     let mut idx_b = 0usize;

    //     let mut best = cutoff;
    //     let mut meet_node: Option<usize> = None;

    //     let mut have_f = false;
    //     let mut have_b = false;

    //     loop {
    //         let mut progressed = false;

    //         // ---------------- FORWARD ----------------
    //         if cur_f < best {
    //             let node_opt = loop {
    //                 if let Some(n) = self.buckets_f[idx_f].pop() {
    //                     break Some(n);
    //                 }
    //                 cur_f += 1;
    //                 if cur_f >= best {
    //                     break None;
    //                 }
    //                 idx_f = (idx_f + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 have_f = true;
    //                 let du = self.dist_f[u];
    //                 cur_f = du;

    //                 println!("[FWD] pop u={u}, dist_f={du}, cur_f={cur_f}");

    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;

    //                     if nd < self.dist_f[v] {
    //                         println!("    [FWD relax] {u}->{v} w={w}, nd={nd}");
    //                         self.dist_f[v] = nd;
    //                         self.pred_f[v] = u as u32;
    //                         self.buckets_f[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }

    //                     if self.dist_b[v] != u32::MAX {
    //                         let cand = nd + self.dist_b[v];
    //                         println!(
    //                             "    [FWD meet?] v={v}, nd={nd}, dist_b[v]={}, cand={cand}",
    //                             self.dist_b[v]
    //                         );
    //                         if cand < best {
    //                             println!(
    //                                 "    >>> UPDATE BEST (FWD) best {best} -> {cand} at meet={v}"
    //                             );
    //                             best = cand;
    //                             meet_node = Some(v);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         // ---------------- BACKWARD ----------------
    //         if cur_b < best {
    //             let node_opt = loop {
    //                 if let Some(n) = self.buckets_b[idx_b].pop() {
    //                     break Some(n);
    //                 }
    //                 cur_b += 1;
    //                 if cur_b >= best {
    //                     break None;
    //                 }
    //                 idx_b = (idx_b + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 have_b = true;
    //                 let du = self.dist_b[u];
    //                 cur_b = du;

    //                 println!("[BWD] pop u={u}, dist_b={du}, cur_b={cur_b}");

    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;

    //                     if nd < self.dist_b[v] {
    //                         println!("    [BWD relax] {u}->{v} w={w}, nd={nd}");
    //                         self.dist_b[v] = nd;
    //                         self.pred_b[v] = u as u32;
    //                         self.buckets_b[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }

    //                     if self.dist_f[v] != u32::MAX {
    //                         let cand = nd + self.dist_f[v];
    //                         println!(
    //                             "    [BWD meet?] v={v}, nd={nd}, dist_f[v]={}, cand={cand}",
    //                             self.dist_f[v]
    //                         );
    //                         if cand < best {
    //                             println!(
    //                                 "    >>> UPDATE BEST (BWD) best {best} -> {cand} at meet={v}"
    //                             );
    //                             best = cand;
    //                             meet_node = Some(v);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         if !progressed {
    //             println!("No progress — terminating");
    //             break;
    //         }

    //         if have_f && have_b && (cur_f + cur_b >= best) {
    //             println!(
    //                 "STOP CONDITION TRIGGERED: cur_f({cur_f}) + cur_b({cur_b}) >= best({best})"
    //             );
    //             break;
    //         }
    //     }

    //     println!("=== FINAL: best={best}, meet_node={meet_node:?} ===");
    //     meet_node.map(|m| (best, m))
    // }

    // pub fn dials_path_bidir(
    //     &mut self,
    //     adjacency: &[SmallVec<[(usize, usize); 4]>],
    //     start: usize,
    //     goal: usize,
    //     cutoff: u32,
    // ) -> Option<(u32, usize)> {
    //     bidir_dijkstra(
    //         adjacency,
    //         start,
    //         goal,
    //         cutoff,
    //         &mut self.pred_f,
    //         &mut self.pred_b,
    //     )
    // }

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

    // pub fn dials_path_bidir(
    //     &mut self,
    //     adjacency: &[SmallVec<[(usize, usize); 4]>],
    //     start: usize,
    //     goal: usize,
    //     cutoff: u32,
    // ) -> Option<(u32, usize)> {
    //     const MAX_WEIGHT: usize = 3;

    //     let n = adjacency.len();
    //     if start >= n || goal >= n {
    //         return None;
    //     }
    //     if start == goal {
    //         return Some((0, start));
    //     }

    //     let rev = build_reverse_adjacency(adjacency);

    //     // reset
    //     self.dist_f.fill(u32::MAX);
    //     self.dist_b.fill(u32::MAX);
    //     self.pred_f.fill(u32::MAX);
    //     self.pred_b.fill(u32::MAX);
    //     for b in &mut self.buckets_f {
    //         b.clear();
    //     }
    //     for b in &mut self.buckets_b {
    //         b.clear();
    //     }

    //     self.dist_f[start] = 0;
    //     self.dist_b[goal] = 0;
    //     self.buckets_f[0].push(start);
    //     self.buckets_b[0].push(goal);

    //     // current distance layers (min unsettled distances)
    //     let mut layer_f: u32 = 0;
    //     let mut layer_b: u32 = 0;
    //     let mut idx_f: usize = 0;
    //     let mut idx_b: usize = 0;

    //     let mut best = cutoff;
    //     let mut meet_node: Option<usize> = None;

    //     let mut have_f = false;
    //     let mut have_b = false;

    //     loop {
    //         let mut progressed = false;

    //         // ---------- FORWARD ----------
    //         if layer_f < best {
    //             let node_opt = loop {
    //                 if let Some(u) = self.buckets_f[idx_f].pop() {
    //                     break Some(u);
    //                 }
    //                 layer_f += 1;
    //                 if layer_f >= best {
    //                     break None;
    //                 }
    //                 idx_f = (idx_f + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 have_f = true;

    //                 let du = self.dist_f[u];

    //                 // relax neighbors (forward)
    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;
    //                     if nd < self.dist_f[v] && nd < cutoff {
    //                         self.dist_f[v] = nd;
    //                         self.pred_f[v] = u as u32;
    //                         self.buckets_f[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }
    //                 }

    //                 // meet only on popped node u
    //                 if self.dist_b[u] != u32::MAX {
    //                     let cand = du + self.dist_b[u];
    //                     if cand < best {
    //                         best = cand;
    //                         meet_node = Some(u);
    //                     }
    //                 }
    //             }
    //         }

    //         // ---------- BACKWARD ----------
    //         if layer_b < best {
    //             let node_opt = loop {
    //                 if let Some(u) = self.buckets_b[idx_b].pop() {
    //                     break Some(u);
    //                 }
    //                 layer_b += 1;
    //                 if layer_b >= best {
    //                     break None;
    //                 }
    //                 idx_b = (idx_b + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 have_b = true;

    //                 let du = self.dist_b[u];

    //                 // relax neighbors (reverse edges)
    //                 for &(v, w) in &rev[u] {
    //                     let nd = du + w as u32;
    //                     if nd < self.dist_b[v] && nd < cutoff {
    //                         self.dist_b[v] = nd;
    //                         self.pred_b[v] = u as u32;
    //                         self.buckets_b[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }
    //                 }

    //                 // meet only on popped node u
    //                 if self.dist_f[u] != u32::MAX {
    //                     let cand = du + self.dist_f[u];
    //                     if cand < best {
    //                         best = cand;
    //                         meet_node = Some(u);
    //                     }
    //                 }
    //             }
    //         }

    //         if !progressed {
    //             break;
    //         }

    //         // canonical bidirectional stop condition
    //         if have_f && have_b && (layer_f + layer_b >= best) {
    //             break;
    //         }
    //     }

    //     meet_node.map(|m| (best, m))
    // }

    // Current fast but still has an +1 gap error in 10 of 2_000 test cases.
    // pub fn dials_path_bidir(
    //     &mut self,
    //     adjacency: &[SmallVec<[(usize, usize); 4]>],
    //     start: usize,
    //     goal: usize,
    //     cutoff: u32,
    // ) -> Option<(u32, usize)> {
    //     const MAX_WEIGHT: usize = 3;

    //     if start >= self.dist_f.len() || goal >= self.dist_f.len() {
    //         return None;
    //     }

    //     self.dist_f.fill(u32::MAX);
    //     self.dist_b.fill(u32::MAX);
    //     self.pred_f.fill(u32::MAX);
    //     self.pred_b.fill(u32::MAX);
    //     for b in &mut self.buckets_f {
    //         b.clear();
    //     }
    //     for b in &mut self.buckets_b {
    //         b.clear();
    //     }

    //     self.dist_f[start] = 0;
    //     self.dist_b[goal] = 0;
    //     self.buckets_f[0].push(start);
    //     self.buckets_b[0].push(goal);

    //     let mut cur_f = 0u32;
    //     let mut cur_b = 0u32;
    //     let mut idx_f = 0usize;
    //     let mut idx_b = 0usize;

    //     let mut best = cutoff;
    //     let mut meet_node: Option<usize> = None;

    //     let mut have_f = false;
    //     let mut have_b = false;

    //     loop {
    //         let mut progressed = false;

    //         // forward
    //         if cur_f < best {
    //             let node_opt = loop {
    //                 if let Some(n) = self.buckets_f[idx_f].pop() {
    //                     let d = self.dist_f[n];
    //                     if d == u32::MAX {
    //                         continue;
    //                     }
    //                     let correct_idx = (d as usize) & MAX_WEIGHT;
    //                     if correct_idx != idx_f {
    //                         continue; // stale; newer entry handles it
    //                     }
    //                     if d < cur_f {
    //                         continue; // already processed
    //                     }
    //                     if d > cur_f {
    //                         self.buckets_f[idx_f].push(n); // future; reinsert
    //                         continue;
    //                     }
    //                     // d == cur_f and correct bucket
    //                     break Some(n);
    //                 }
    //                 cur_f += 1;
    //                 if cur_f >= best {
    //                     break None;
    //                 }
    //                 idx_f = (idx_f + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 have_f = true;

    //                 let du = self.dist_f[u];

    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;
    //                     if nd < self.dist_f[v] {
    //                         self.dist_f[v] = nd;
    //                         self.pred_f[v] = u as u32;
    //                         self.buckets_f[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }
    //                     if self.dist_b[v] != u32::MAX {
    //                         let cand = nd + self.dist_b[v];
    //                         if cand < best {
    //                             best = cand;
    //                             meet_node = Some(v);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         // backward
    //         if cur_b < best {
    //             let node_opt = loop {
    //                 if let Some(n) = self.buckets_b[idx_b].pop() {
    //                     let d = self.dist_b[n];
    //                     if d == u32::MAX {
    //                         continue;
    //                     }
    //                     let correct_idx = (d as usize) & MAX_WEIGHT;
    //                     if correct_idx != idx_b {
    //                         continue; // stale; newer entry handles it
    //                     }
    //                     if d < cur_b {
    //                         continue; // already processed
    //                     }
    //                     if d > cur_b {
    //                         self.buckets_b[idx_b].push(n); // future; reinsert
    //                         continue;
    //                     }
    //                     // d == cur_b and correct bucket
    //                     break Some(n);
    //                 }
    //                 cur_b += 1;
    //                 if cur_b >= best {
    //                     break None;
    //                 }
    //                 idx_b = (idx_b + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 have_b = true;

    //                 let du = self.dist_b[u];

    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;
    //                     if nd < self.dist_b[v] {
    //                         self.dist_b[v] = nd;
    //                         self.pred_b[v] = u as u32;
    //                         self.buckets_b[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }
    //                     if self.dist_f[v] != u32::MAX {
    //                         let cand = nd + self.dist_f[v];
    //                         if cand < best {
    //                             best = cand;
    //                             meet_node = Some(v);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         if !progressed {
    //             break;
    //         }

    //         if have_f && have_b && (cur_f + cur_b + 1 >= best) {
    //             break;
    //         }
    //     }

    //     meet_node.map(|m| (best, m))
    // }

    // // Faster than the one below but the same incorrect results.
    // pub fn dials_path_bidir(
    //     &mut self,
    //     adjacency: &[SmallVec<[(usize, usize); 4]>],
    //     start: usize,
    //     goal: usize,
    //     cutoff: u32,
    // ) -> Option<(u32, usize)> {
    //     const MAX_WEIGHT: usize = 3;

    //     if start >= self.dist_f.len() || goal >= self.dist_f.len() {
    //         return None;
    //     }

    //     self.dist_f.fill(u32::MAX);
    //     self.dist_b.fill(u32::MAX);
    //     self.pred_f.fill(u32::MAX);
    //     self.pred_b.fill(u32::MAX);
    //     for b in &mut self.buckets_f {
    //         b.clear();
    //     }
    //     for b in &mut self.buckets_b {
    //         b.clear();
    //     }

    //     self.dist_f[start] = 0;
    //     self.dist_b[goal] = 0;
    //     self.buckets_f[0].push(start);
    //     self.buckets_b[0].push(goal);

    //     let mut cur_f = 0u32;
    //     let mut cur_b = 0u32;
    //     let mut idx_f = 0usize;
    //     let mut idx_b = 0usize;

    //     let mut best = cutoff;
    //     let mut meet_node: Option<usize> = None;

    //     let mut have_f = false;
    //     let mut have_b = false;

    //     loop {
    //         let mut progressed = false;

    //         // forward
    //         if cur_f < best {
    //             let node_opt = loop {
    //                 if let Some(n) = self.buckets_f[idx_f].pop() {
    //                     break Some(n);
    //                 }
    //                 cur_f += 1;
    //                 if cur_f >= best {
    //                     break None;
    //                 }
    //                 idx_f = (idx_f + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 have_f = true;
    //                 let du = self.dist_f[u];
    //                 debug_assert!(du >= cur_f);
    //                 cur_f = du; // ensure cur_f tracks the true distance of this node

    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;
    //                     if nd < self.dist_f[v] {
    //                         self.dist_f[v] = nd;
    //                         self.pred_f[v] = u as u32;
    //                         self.buckets_f[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }
    //                     if self.dist_b[v] != u32::MAX {
    //                         let cand = nd + self.dist_b[v];
    //                         if cand < best {
    //                             best = cand;
    //                             meet_node = Some(v);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         // backward
    //         if cur_b < best {
    //             let node_opt = loop {
    //                 if let Some(n) = self.buckets_b[idx_b].pop() {
    //                     break Some(n);
    //                 }
    //                 cur_b += 1;
    //                 if cur_b >= best {
    //                     break None;
    //                 }
    //                 idx_b = (idx_b + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 have_b = true;
    //                 let du = self.dist_b[u];
    //                 debug_assert!(du >= cur_f);
    //                 cur_b = du; // ensure cur_b tracks the true distance of this node

    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;
    //                     if nd < self.dist_b[v] {
    //                         self.dist_b[v] = nd;
    //                         self.pred_b[v] = u as u32;
    //                         self.buckets_b[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }
    //                     if self.dist_f[v] != u32::MAX {
    //                         let cand = nd + self.dist_f[v];
    //                         if cand < best {
    //                             best = cand;
    //                             meet_node = Some(v);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         if !progressed {
    //             break;
    //         }

    //         // only apply the stopping rule once both sides have actually expanded at least once
    //         if have_f && have_b && (cur_f + cur_b >= best) {
    //             break;
    //         }
    //     }

    //     meet_node.map(|m| (best, m))
    // }

    // pub fn dials_path_bidir(
    //     &mut self,
    //     adjacency: &[SmallVec<[(usize, usize); 4]>],
    //     start: usize,
    //     goal: usize,
    //     cutoff: u32,
    // ) -> Option<(u32, usize)> {
    //     const MAX_WEIGHT: usize = 3;

    //     if start >= self.dist_f.len() || goal >= self.dist_f.len() {
    //         return None;
    //     }

    //     self.dist_f.fill(u32::MAX);
    //     self.dist_b.fill(u32::MAX);
    //     self.pred_f.fill(u32::MAX);
    //     self.pred_b.fill(u32::MAX);
    //     for b in &mut self.buckets_f {
    //         b.clear();
    //     }
    //     for b in &mut self.buckets_b {
    //         b.clear();
    //     }

    //     self.dist_f[start] = 0;
    //     self.dist_b[goal] = 0;
    //     self.buckets_f[0].push(start);
    //     self.buckets_b[0].push(goal);

    //     let mut cur_f = 0u32;
    //     let mut cur_b = 0u32;
    //     let mut idx_f = 0usize;
    //     let mut idx_b = 0usize;

    //     let mut best = cutoff;
    //     let mut meet_node: Option<usize> = None;

    //     loop {
    //         let mut progressed = false;

    //         // forward
    //         if cur_f < best {
    //             let node_opt = loop {
    //                 if let Some(n) = self.buckets_f[idx_f].pop() {
    //                     break Some(n);
    //                 }
    //                 cur_f += 1;
    //                 if cur_f >= best {
    //                     break None;
    //                 }
    //                 idx_f = (idx_f + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 let du = self.dist_f[u];

    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;
    //                     if nd < self.dist_f[v] {
    //                         self.dist_f[v] = nd;
    //                         self.pred_f[v] = u as u32;
    //                         self.buckets_f[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }
    //                     if self.dist_b[v] != u32::MAX {
    //                         let cand = nd + self.dist_b[v];
    //                         if cand < best {
    //                             best = cand;
    //                             meet_node = Some(v);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         // backward
    //         if cur_b < best {
    //             let node_opt = loop {
    //                 if let Some(n) = self.buckets_b[idx_b].pop() {
    //                     break Some(n);
    //                 }
    //                 cur_b += 1;
    //                 if cur_b >= best {
    //                     break None;
    //                 }
    //                 idx_b = (idx_b + 1) & MAX_WEIGHT;
    //             };

    //             if let Some(u) = node_opt {
    //                 progressed = true;
    //                 let du = self.dist_b[u];

    //                 for &(v, w) in &adjacency[u] {
    //                     let nd = du + w as u32;
    //                     if nd < self.dist_b[v] {
    //                         self.dist_b[v] = nd;
    //                         self.pred_b[v] = u as u32;
    //                         self.buckets_b[(nd as usize) & MAX_WEIGHT].push(v);
    //                     }
    //                     if self.dist_f[v] != u32::MAX {
    //                         let cand = nd + self.dist_f[v];
    //                         if cand < best {
    //                             best = cand;
    //                             meet_node = Some(v);
    //                         }
    //                     }
    //                 }
    //             }
    //         }

    //         if !progressed {
    //             break;
    //         }

    //         if cur_f + cur_b >= best {
    //             break;
    //         }
    //     }

    //     meet_node.map(|m| (best, m))
    // }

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

    pub fn rebuild_path_bidir(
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

    /// Populate connected_pairs as frontier covers pairs
    fn find_connected_pairs(&mut self, violated: &mut IntSet<usize>) -> bool {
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
    fn primal_dual_batch_generator(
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
                if self.pd_y[v] >= self.exploration_data.index_to_weight[&v] {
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
            pair_batches = self.primal_dual_batch_generator(pairs);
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

                    let path = self.rebuild_path_bidir(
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

    pub fn greedy_shortest_shared_paths_dbg(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        if pairs.is_empty() {
            return Vec::new();
        }

        let mut adj = self.exploration_data.index_to_weighted_neighbors.clone();
        let tail_adj_pos = self.exploration_data.arc_key_tail_adj_index.clone();

        let mut active_pairs = pairs.to_owned();
        let mut best_predecessors = vec![u32::MAX; self.predecessors.len()];
        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        loop {
            if active_pairs.is_empty() {
                break;
            }

            self.dials_log_pair_weights(&active_pairs, &adj);

            let mut best_index = usize::MAX;
            let mut best_pair = None;
            let mut best_weight = u32::MAX;

            for (i, &(s, t)) in active_pairs.iter().enumerate() {
                if let Some(w) = self.dials_path(&adj, s, t, best_weight) {
                    best_index = i;
                    best_pair = Some((s, t));
                    best_weight = w;
                    best_predecessors.copy_from_slice(&self.predecessors);
                }
            }

            if let Some(pair) = best_pair {
                self.dials_log_selected_pair(pair, best_weight);

                active_pairs.swap_remove(best_index);

                let path = self.rebuild_path_from(&best_predecessors, &pair);
                self.dials_log_selected_path(&path);

                ordered_removables.extend(&path);

                self.dials_log_augmented_edges(&path);

                for window in path.windows(2) {
                    let &[u, v] = window else { continue };
                    let v_adj_pos = tail_adj_pos[&(u, v)];
                    let u_adj_pos = tail_adj_pos[&(v, u)];
                    adj[u][v_adj_pos].1 = 0;
                    adj[v][u_adj_pos].1 = 0;
                }
            } else {
                break;
            }
        }

        let mut seen = IntSet::default();
        ordered_removables
            .into_iter()
            .filter(|&idx| seen.insert(idx))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::{Rng, SeedableRng, rngs::StdRng};

    #[test]
    fn test_pair_shortest_paths() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DialsRouter::new(None);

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

        let mut test_router = DialsRouter::new(None);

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

        let mut router = DialsRouter::new(None);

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
