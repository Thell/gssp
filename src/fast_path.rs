// fast_path.rs

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use fast_paths::{
    FastGraph, InputGraph, Params, ParamsWithOrder, PathCalculator, ShortestPath,
    prepare_with_order_with_params,
};
use nohash_hasher::IntSet;

use crate::new_common::ExplorationData;
use crate::new_common::PDBatchGenerator;
use crate::new_common::canonicalize_pairs;

#[allow(unused)]
pub struct FastPathsRouter {
    pub exploration_data: ExplorationData,

    // PD generator
    pub batch_generator: PDBatchGenerator,

    // Fastpaths
    pub input_graph: InputGraph,
    pub fast_graph: FastGraph,
    pub calc: PathCalculator,
    pub node_ordering: Vec<usize>,
}

impl FastPathsRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);

        let batch_generator = PDBatchGenerator::new(&exploration_data);

        // NOTE: fast_paths does not allow zero weight edges.
        // Scaling by a weight factor >= max(w(i)) * ∑w(i) allows a nominal weight of 1 to be
        // the reduced 'zero weight' edge cost ensuring the results are correct.
        // I've rounded up to 10_000 for simplisticity.
        let mut input_graph = InputGraph::new();
        let ref_graph = &exploration_data.ref_graph;
        for arc_idx in ref_graph.edge_indices() {
            if let Some((u_idx, v_idx)) = ref_graph.edge_endpoints(arc_idx) {
                let mut w = ref_graph.edge_weight(arc_idx).unwrap() * 10_000;
                if w == 0 {
                    w = 1;
                }
                input_graph.add_edge(u_idx.index(), v_idx.index(), w);
            }
        }
        input_graph.freeze();

        // These params provide the fastest preparation time.
        // let params = Params::new(0.20, 0, 0, 0); // default: 0.1, 500, 100, 500
        // let fast_graph = fast_paths::prepare_with_params(&input_graph, &params);

        // These params provide the fastest query time.
        let params = Params::new(0.1, 200, 200, 200); // default: 0.1, 500, 100, 500
        let fast_graph = fast_paths::prepare_with_params(&input_graph, &params);

        let calc = fast_paths::create_calculator(&fast_graph);
        let node_ordering = fast_graph.get_node_ordering().to_vec();

        FastPathsRouter {
            exploration_data,
            batch_generator,
            input_graph,
            fast_graph,
            calc,
            node_ordering,
        }
    }

    pub fn query_wp(&mut self, start_wp: usize, goal_wp: usize) -> Option<Vec<usize>> {
        let s = *self.exploration_data.waypoint_to_index.get(&start_wp)?;
        let t = *self.exploration_data.waypoint_to_index.get(&goal_wp)?;

        let result = self.calc.calc_path(&self.fast_graph, s, t)?;
        let path = result.get_nodes();
        Some(self.exploration_data.index_to_waypoint_many(path))
    }

    pub fn greedy_shortest_shared_paths(&mut self, pairs: &Vec<(usize, usize)>) -> Vec<usize> {
        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        // NOTE: Sorting pairs first by target then by source gives better approximations.
        let mut pairs = canonicalize_pairs(pairs);
        pairs.sort_by_key(|&(s, t)| (t, s));

        let inbound_neighbors = self.exploration_data.index_to_in_neighbors.clone();
        let mut input_graph = self.input_graph.clone();

        // All terminals of all pairs are paid for in advance with zero-weight augmentation
        input_graph.thaw();
        pairs.iter().for_each(|pair| {
            for v in [pair.0, pair.1] {
                for &n in inbound_neighbors[v].iter() {
                    input_graph.add_edge(n, v, 0);
                }
            }
        });
        input_graph.freeze();

        // Smaller values mean slower queries, more shortcuts, but a faster preparation.
        let params = ParamsWithOrder::new(0); // default 100
        let mut fast_graph =
            prepare_with_order_with_params(&input_graph, &self.node_ordering, &params)
                .expect("node ordering should prepare graph");
        let mut calc = fast_paths::create_calculator(&fast_graph);

        for batch in self.batch_generator.generate_pair_batches(&pairs, 50) {
            let mut active_pairs = batch.to_vec();

            loop {
                let mut best_index = usize::MAX;
                let mut best_path: Option<ShortestPath> = None;
                let mut best_weight = u32::MAX;

                for (i, &(s, t)) in active_pairs.iter().enumerate() {
                    if let Some(shortest_path) = calc.calc_path(&fast_graph, s, t) {
                        let w = shortest_path.get_weight() as u32;
                        if w < best_weight {
                            best_index = i;
                            best_weight = w;
                            best_path = Some(shortest_path);

                            if w == 0 {
                                break;
                            }
                        }
                    }
                }

                if let Some(shortest_path) = best_path {
                    active_pairs.swap_remove(best_index);

                    let path = shortest_path.get_nodes();
                    ordered_removables.extend(path);

                    // Zero-weight augmentation to encourage shared paths.
                    // Once a node is settled it is paid for and all incoming edges are free.
                    // NOTE: fast_paths does not allow zero weight edges
                    // so we use a nominal weight of 1 which is the reduced 'zero weight' edge cost
                    // after the initial scaling by weight_factor was applied to the input graph.
                    // This is not ideal as the hop count becomes a part of the weight, but it works.
                    input_graph.thaw();
                    for &v in path {
                        for &u in &inbound_neighbors[v] {
                            input_graph.add_edge(u, v, 1);
                        }
                    }
                    input_graph.freeze();
                    fast_graph =
                        prepare_with_order_with_params(&input_graph, &self.node_ordering, &params)
                            .expect("node ordering should prepare graph");
                    calc = fast_paths::create_calculator(&fast_graph);
                } else {
                    break;
                }
            }
        }

        // Remove duplicates (omit pair terminals)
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

        let mut router = FastPathsRouter::new(None);

        let idx_to_wp = router.exploration_data.index_to_waypoint.clone();
        let num_nodes = router.exploration_data.num_nodes;

        let mut rng = StdRng::seed_from_u64(9999);

        for _ in 0..100 {
            let s_idx = rng.random_range(0..num_nodes);
            let t_idx = rng.random_range(0..num_nodes);

            let s_wp = idx_to_wp[s_idx];
            let t_wp = idx_to_wp[t_idx];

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

        let mut test_router = FastPathsRouter::new(None);

        let wp_pairs_vec = test_router
            .exploration_data
            .generate_wp_pairs_seeded(50, false, None);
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
            assert!(false);
        }
    }

    #[test]
    fn test_basic_greedy_shortest_shared_paths_correctness() {
        let ed = ExplorationData::load_from_json(None);

        let mut router = FastPathsRouter::new(None);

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
}
