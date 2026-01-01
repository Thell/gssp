// dijkstra.rs

// Reference implmentation of the greedy shared shortest paths algorithm.

use nohash_hasher::IntSet;
use petgraph::algo::astar;
use petgraph::graph::NodeIndex;
use petgraph::stable_graph::StableDiGraph;

use crate::common::ExplorationData;

pub trait InstrumentedGreedy {
    fn log_pair_weights(&self, pairs: &[(usize, usize)], graph: &StableDiGraph<usize, usize>);
    fn log_selected_pair(&self, pair: (usize, usize), weight: usize);
    fn log_selected_path(&self, path: &[NodeIndex]);
    fn log_augmented_edges(&self, path: &[NodeIndex]);
}

pub struct DijkstraRouter {
    pub exploration_data: ExplorationData,
    pub graph: StableDiGraph<usize, usize>,
}

impl InstrumentedGreedy for DijkstraRouter {
    fn log_pair_weights(&self, pairs: &[(usize, usize)], graph: &StableDiGraph<usize, usize>) {
        println!("pair weights:");
        for &(s, t) in pairs {
            let w = self.dijkstra_path(graph, s, t).map(|(w, _)| w);
            println!("  ({s}, {t}) -> {:?}", w);
        }
    }

    fn log_selected_pair(&self, pair: (usize, usize), weight: usize) {
        println!("selected pair: {:?} with weight {}", pair, weight);
    }

    fn log_selected_path(&self, path: &[NodeIndex]) {
        let p: Vec<_> = path.iter().map(|n| n.index()).collect();
        println!("selected path: {:?}", p);
    }

    fn log_augmented_edges(&self, _path: &[NodeIndex]) {
        println!("augmented edges:");
        // for w in path.windows(2) {
        //     println!("  {} -> {}", w[0].index(), w[1].index());
        // }
    }
}

impl DijkstraRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let graph = exploration_data.ref_graph.clone();
        DijkstraRouter {
            exploration_data,
            graph,
        }
    }

    pub fn query_wp(&self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
        let s = self.exploration_data.waypoint_to_index[&start_wp] as usize;
        let t = self.exploration_data.waypoint_to_index[&goal_wp] as usize;
        let (_w, p) = self.dijkstra_path(&self.graph, s, t)?;
        let idx_path = p.iter().map(|n| n.index()).collect::<Vec<_>>();
        Some(self.exploration_data.index_to_waypoint_many(&idx_path))
    }

    pub fn dijkstra_path(
        &self,
        graph: &StableDiGraph<usize, usize>,
        start: usize,
        goal: usize,
    ) -> Option<(usize, Vec<NodeIndex>)> {
        let start = NodeIndex::new(start);
        let goal = NodeIndex::new(goal);
        astar(
            graph,
            start,
            |finish| finish == goal,
            |e| *e.weight(),
            |_| 0, // zero heuristic → pure Dijkstra
        )
    }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        let mut active_pairs = pairs.to_owned();
        let mut graph = self.graph.clone();

        let mut best_path = Vec::new();
        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        while !active_pairs.is_empty() {
            let mut best_index = usize::MAX;
            let mut best_weight = usize::MAX;

            for (i, &(s, t)) in active_pairs.iter().enumerate() {
                if let Some((w, p)) = self.dijkstra_path(&graph, s, t) {
                    if w < best_weight {
                        best_index = i;
                        best_path = p;
                        best_weight = w;
                    }
                }
            }

            if best_index != usize::MAX {
                active_pairs.swap_remove(best_index);

                // Extracted from NodeIndex after main loop.
                ordered_removables.extend_from_slice(&best_path);

                // Zero-weight augmentation.
                for window in best_path.windows(2) {
                    let u_node_idx = window[0];
                    let v_node_idx = window[1];
                    assert!(graph.contains_edge(u_node_idx, v_node_idx));
                    assert!(graph.contains_edge(v_node_idx, u_node_idx));
                    graph.update_edge(u_node_idx, v_node_idx, 0);
                    graph.update_edge(v_node_idx, u_node_idx, 0);
                }
            } else {
                break;
            }
        }

        let mut ordered_removables: Vec<_> = ordered_removables
            .iter()
            .map(|node_idx| node_idx.index())
            .collect();

        // Dedup + remove terminals.
        let mut seen = IntSet::from_iter(pairs.iter().flat_map(|&(s, t)| [s, t]));
        // let mut seen = IntSet::default();
        ordered_removables.retain(|&i| seen.insert(i));
        ordered_removables
    }

    pub fn greedy_shortest_shared_paths_dbg(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        let mut active_pairs = pairs.to_owned();
        let mut graph = self.graph.clone();

        let mut best_path = Vec::new();
        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        while !active_pairs.is_empty() {
            self.log_pair_weights(&active_pairs, &graph);

            let mut best_index = usize::MAX;
            let mut best_weight = usize::MAX;

            for (i, &(s, t)) in active_pairs.iter().enumerate() {
                if let Some((w, p)) = self.dijkstra_path(&graph, s, t) {
                    if w < best_weight {
                        best_index = i;
                        best_path = p;
                        best_weight = w;
                    }
                }
            }

            if best_index != usize::MAX {
                let selected = active_pairs[best_index];
                self.log_selected_pair(selected, best_weight);
                self.log_selected_path(&best_path);

                active_pairs.swap_remove(best_index);
                ordered_removables.extend_from_slice(&best_path);

                self.log_augmented_edges(&best_path);

                for window in best_path.windows(2) {
                    let u = window[0];
                    let v = window[1];
                    graph.update_edge(u, v, 0);
                    graph.update_edge(v, u, 0);
                }
            } else {
                break;
            }
        }

        let mut ordered_removables: Vec<_> = ordered_removables
            .iter()
            .map(|node_idx| node_idx.index())
            .collect();

        // Dedup + remove terminals.
        // let mut seen = IntSet::from_iter(pairs.iter().flat_map(|&(s, t)| [s, t]));
        let mut seen = IntSet::default();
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

        let router = DijkstraRouter::new(None);
        let idx_to_wp = router.exploration_data.index_to_waypoint.clone();
        let num_nodes = router.exploration_data.num_nodes;

        let mut rng = StdRng::seed_from_u64(9999);

        for _ in 0..100 {
            let s_idx = rng.random_range(0..num_nodes);
            let t_idx = rng.random_range(0..num_nodes);

            let s_wp = idx_to_wp[&s_idx];
            let t_wp = idx_to_wp[&t_idx];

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
                        println!("--- COST MISMATCH {} → {} ---", s_wp, t_wp);

                        println!("Router path: {:?}", router_path);
                        println!("Router per-node costs: {:?}", router_costs);
                        println!("Router total cost: {}", router_cost);

                        println!("Dijkstra path: {:?}", dijkstra_wp_path);
                        println!("Dijkstra per-node costs: {:?}", dijkstra_costs);
                        println!("Dijkstra total cost: {}", dijkstra_cost);
                    }

                    assert_eq!(
                        router_cost, dijkstra_cost,
                        "Cost mismatch for {} → {}",
                        s_wp, t_wp
                    );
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
    }

    #[test]
    fn test_pairs_are_connected() {
        let ed = ExplorationData::load_from_json(None);

        let mut test_router = DijkstraRouter::new(None);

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

            test_router.greedy_shortest_shared_paths_dbg(&idx_pairs_vec);
            assert!(false);
        }
    }

    #[test]
    fn test_basic_greedy_shortest_shared_paths_correctness() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = DijkstraRouter::new(None);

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
