// fast_path.rs

use fast_paths::{
    FastGraph, InputGraph, Params, ParamsWithOrder, PathCalculator, prepare_with_order_with_params,
};
use nohash_hasher::IntSet;

use super::common::ExplorationData;

pub trait InstrumentedGreedy {
    fn log_pair_weights(
        &self,
        pairs: &[(usize, usize)],
        calc: &mut PathCalculator,
        fast_graph: &FastGraph,
    );
    fn log_selected_pair(&self, pair: (usize, usize), weight: usize);
    fn log_selected_path(&self, path: &[usize]);
    fn log_augmented_edges(&self, path: &[usize]);
}

#[allow(unused)]
pub struct FastPathsRouter {
    pub exploration_data: ExplorationData,

    pub input_graph: InputGraph,
    pub fast_graph: FastGraph,
    pub calc: PathCalculator,
    pub node_ordering: Vec<usize>,
}

impl InstrumentedGreedy for FastPathsRouter {
    fn log_pair_weights(
        &self,
        pairs: &[(usize, usize)],
        calc: &mut PathCalculator,
        fast_graph: &FastGraph,
    ) {
        println!("pair weights:");
        for &(s, t) in pairs {
            let w = calc.calc_path(fast_graph, s, t).map(|p| p.get_weight());
            println!("  ({s}, {t}) -> {:?}", w);
        }
    }

    fn log_selected_pair(&self, pair: (usize, usize), weight: usize) {
        println!("selected pair: {:?} with weight {}", pair, weight);
    }

    fn log_selected_path(&self, path: &[usize]) {
        println!("selected path: {:?}", path);
    }

    fn log_augmented_edges(&self, path: &[usize]) {
        println!("augmented edges:");
        for w in path.windows(2) {
            println!("  {} -> {}", w[0], w[1]);
        }
    }
}

impl FastPathsRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let ref_graph = &exploration_data.ref_graph;

        // NOTE: fast_paths does not allow zero weight edges.
        // Scaling by a weight factor >= max(w(i)) * ∑w(i) allows a nominal weight of 1 to be
        // the reduced 'zero weight' edge cost ensuring the results are correct.
        // I've rounded up to 10_000 for simplisticity.
        let mut input_graph = InputGraph::new();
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

    /// NOTE: This is for testing performance of pre-sorting within the exploration data.
    pub fn query_idx_distance(&mut self, start_wp: usize, goal_wp: usize) -> usize {
        let s = self.exploration_data.waypoint_to_index[&start_wp];
        let t = self.exploration_data.waypoint_to_index[&goal_wp];
        self.calc
            .calc_path(&self.fast_graph, s, t)
            .unwrap()
            .get_weight()
    }

    pub fn greedy_shortest_shared_paths(
        &mut self,
        pairs: &Vec<(usize, usize)>, // (start_idx, goal_idx)
    ) -> Vec<usize> {
        if pairs.is_empty() {
            return Vec::new();
        }

        let mut active_pairs = pairs.clone();

        // Smaller values mean slower queries, more shortcuts, but a faster preparation. Note that the
        // performance can also strongly depend on the relation between this parameter and
        // Params::max_settled_nodes_contraction that was used to build the FastGraph and obtain the
        // node ordering initially. In most cases you should use the same value for these two parameters.
        let params = ParamsWithOrder::new(0); // default 100

        let mut input_graph = self.input_graph.clone();
        let mut fast_graph =
            prepare_with_order_with_params(&input_graph, &self.node_ordering, &params)
                .expect("node ordering should prepare graph");
        let mut calc = fast_paths::create_calculator(&fast_graph);

        let mut ordered_removables: Vec<usize> =
            Vec::with_capacity(self.exploration_data.num_nodes);

        while let Some((i, _pair, shortest_path)) = active_pairs
            .iter()
            .enumerate()
            .filter_map(|(i, &(s, t))| {
                calc.calc_path(&fast_graph, s, t)
                    .map(|path| (i, (s, t), path))
            })
            .min_by_key(|(_, _, path)| path.get_weight())
        {
            active_pairs.swap_remove(i);

            let path_nodes = shortest_path.get_nodes();

            // NOTE: This will add duplicates which must be removed before returning.
            ordered_removables.extend(path_nodes);

            input_graph.thaw();
            for window in path_nodes.windows(2) {
                // NOTE: fast_paths does not allow zero weight edges
                // so we use a nominal weight of 1 which is the reduced 'zero weight' edge cost
                // after the initial scaling by weight_factor was applied to the input graph.
                // This is not ideal as the hop count becomes a part of the weight, but it works.
                input_graph.add_edge_bidir(window[0], window[1], 1);
            }
            input_graph.freeze();

            fast_graph = prepare_with_order_with_params(&input_graph, &self.node_ordering, &params)
                .expect("node ordering should prepare graph");
            calc = fast_paths::create_calculator(&fast_graph);
        }

        // NOTE: final result must not have any terminals or duplicates.
        let mut seen = IntSet::from_iter(pairs.iter().flat_map(|&(s, t)| [s, t]));
        // let mut seen = IntSet::default();
        ordered_removables
            .into_iter()
            .filter(|&idx| seen.insert(idx))
            .collect()
    }

    pub fn greedy_shortest_shared_paths_dbg(&mut self, pairs: &Vec<(usize, usize)>) -> Vec<usize> {
        if pairs.is_empty() {
            return Vec::new();
        }

        let mut active_pairs = pairs.clone();

        let params = ParamsWithOrder::new(0);

        let mut input_graph = self.input_graph.clone();
        let mut fast_graph =
            prepare_with_order_with_params(&input_graph, &self.node_ordering, &params)
                .expect("node ordering should prepare graph");
        let mut calc = fast_paths::create_calculator(&fast_graph);

        let mut ordered_removables = Vec::with_capacity(self.exploration_data.num_nodes);

        while !active_pairs.is_empty() {
            let pairs_vec: Vec<_> = active_pairs.iter().copied().collect();
            self.log_pair_weights(&pairs_vec, &mut calc, &fast_graph);

            let (i, pair, shortest_path) = active_pairs
                .iter()
                .enumerate()
                .filter_map(|(i, &(s, t))| {
                    calc.calc_path(&fast_graph, s, t).map(|p| (i, (s, t), p))
                })
                .min_by_key(|(_, _, p)| p.get_weight())
                .expect("at least one pair");

            let weight = shortest_path.get_weight();
            self.log_selected_pair(pair, weight);

            let path_nodes = shortest_path.get_nodes();
            self.log_selected_path(path_nodes);

            active_pairs.swap_remove(i);

            ordered_removables.extend(path_nodes);

            self.log_augmented_edges(path_nodes);

            input_graph.thaw();
            for w in path_nodes.windows(2) {
                input_graph.add_edge_bidir(w[0], w[1], 1);
            }
            input_graph.freeze();

            fast_graph = prepare_with_order_with_params(&input_graph, &self.node_ordering, &params)
                .expect("node ordering should prepare graph");
            calc = fast_paths::create_calculator(&fast_graph);
        }

        // let mut seen = IntSet::from_iter(pairs.iter().flat_map(|&(s, t)| [s, t]));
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

        let mut router = FastPathsRouter::new(None);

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

        let mut test_router = FastPathsRouter::new(None);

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
