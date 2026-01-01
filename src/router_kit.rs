// router_kit.rs

use nohash_hasher::{BuildNoHashHasher, IntMap, IntSet};
use rapidhash::{HashMapExt, RapidHashMap};
use routingkit_cch::{CCH, CCHMetric, CCHMetricPartialUpdater, CCHQuery, compute_order_degree};

use crate::common::ExplorationData;

pub trait InstrumentedGreedyRK {
    fn rk_log_pair_weights(&self, pairs: &[(usize, usize)], metric: &CCHMetric);
    fn rk_log_selected_pair(&self, pair: (usize, usize), weight: u32);
    fn rk_log_selected_path(&self, path: &[u32]);
    fn rk_log_augmented_edges(&self, path: &[u32]);
}

pub struct RoutingKitRouter {
    pub exploration_data: ExplorationData,

    pub cch: CCH,
    pub weights: Vec<u32>,
    arc_ids: RapidHashMap<(u32, u32), u32>,
}

impl InstrumentedGreedyRK for RoutingKitRouter {
    fn rk_log_pair_weights(&self, pairs: &[(usize, usize)], metric: &CCHMetric) {
        println!("pair weights:");
        for &(s, t) in pairs {
            let mut q = CCHQuery::new(metric);
            q.add_source(s as u32, 0);
            q.add_target(t as u32, 0);
            let w = q.run().distance();
            println!("  ({s}, {t}) -> {:?}", w);
        }
    }

    fn rk_log_selected_pair(&self, pair: (usize, usize), weight: u32) {
        println!("selected pair: {:?} with weight {}", pair, weight);
    }

    fn rk_log_selected_path(&self, path: &[u32]) {
        println!("selected path: {:?}", path);
    }

    fn rk_log_augmented_edges(&self, path: &[u32]) {
        println!("augmented edges:");
        for w in path.windows(2) {
            println!("  {} -> {}", w[0], w[1]);
        }
    }
}

impl RoutingKitRouter {
    pub fn new(path: Option<&str>) -> Self {
        let exploration_data = ExplorationData::load_from_json(path);
        let ref_graph = &exploration_data.ref_graph;

        let mut tail = Vec::new();
        let mut head = Vec::new();
        let mut weights = Vec::new();
        let mut arc_ids = RapidHashMap::with_capacity(ref_graph.edge_count());

        for arc_idx in ref_graph.edge_indices() {
            if let Some((u_idx, v_idx)) = ref_graph.edge_endpoints(arc_idx) {
                tail.push(u_idx.index() as u32);
                head.push(v_idx.index() as u32);
                weights.push(*ref_graph.edge_weight(arc_idx).unwrap() as u32);
                arc_ids.insert(
                    (u_idx.index() as u32, v_idx.index() as u32),
                    arc_idx.index() as u32,
                );
            }
        }

        let order = compute_order_degree(exploration_data.num_nodes as u32, &tail, &head);
        let cch = CCH::new(&order, &tail, &head, |_| {}, false);

        RoutingKitRouter {
            exploration_data,
            cch,
            weights,
            arc_ids,
        }
    }

    pub fn query_wp(
        &self,
        metric: &CCHMetric,
        start_wp: usize,
        goal_wp: usize,
    ) -> Option<Vec<usize>> {
        let s = self.exploration_data.waypoint_to_index[&start_wp] as u32;
        let t = self.exploration_data.waypoint_to_index[&goal_wp] as u32;

        let mut q = CCHQuery::new(metric);
        q.add_source(s, 0);
        q.add_target(t, 0);

        let res = q.run();
        res.distance()?;

        let tmp = res.node_path().to_vec();
        let tmp: Vec<_> = tmp.iter().map(|&x| x as usize).collect();
        let path_wp = self.exploration_data.index_to_waypoint_many(&tmp);
        Some(path_wp)
    }

    pub fn routerkit_path(
        &self,
        query: &mut CCHQuery,
        s: usize,
        t: usize,
    ) -> Option<(Vec<u32>, u32)> {
        query.add_source(s as u32, 0);
        query.add_target(t as u32, 0);
        let query_result = query.run();
        if query_result.distance().is_some() {
            Some((
                query_result.node_path().to_vec(),
                query_result.distance().unwrap(),
            ))
        } else {
            None
        }
    }

    pub fn greedy_shortest_shared_paths(
        &mut self,
        pairs: &[(usize, usize)], // (start_idx, goal_idx)
    ) -> Vec<usize> {
        if pairs.is_empty() {
            return Vec::new();
        }

        let mut active_pairs = pairs.to_owned();
        let mut metric = CCHMetric::new(&self.cch, self.weights.clone());
        let mut updater = CCHMetricPartialUpdater::new(&self.cch);

        let mut ordered_removables: Vec<u32> = Vec::with_capacity(self.exploration_data.num_nodes);

        let mut updates_map = IntMap::with_capacity_and_hasher(
            self.exploration_data.ref_graph.edge_count(),
            BuildNoHashHasher::default(),
        );

        while !active_pairs.is_empty() {
            // NOTE: Query must be initialized for each iteration with the most recent updated
            // metric but can be reused across queries for the current shortest path.
            let mut query = CCHQuery::new(&metric);
            if let Some((i, (_s, _t), _weight, path)) = active_pairs
                .iter()
                .enumerate()
                .filter_map(|(i, &(s, t))| {
                    self.routerkit_path(&mut query, s, t)
                        .map(|(p, w)| (i, (s, t), w, p))
                })
                .min_by_key(|&(_, _, weight, _)| weight)
            {
                active_pairs.swap_remove(i);
                updates_map.clear();
                ordered_removables.extend_from_slice(&path);

                // NOTE: This is a bit hacky but is faster than contructing a fresh hashmap
                // every time __and__ faster than directly extending the updates_map.
                // (apply expects `T: IntoIterator<Item = (&'b u32, &'b u32)>`)
                let mut updates = Vec::with_capacity(path.len() * 2);
                updates.extend(path.windows(2).flat_map(|window| {
                    let u = window[0];
                    let v = window[1];
                    let arc_id_uv = self.arc_ids[&(u, v)];
                    let arc_id_vu = self.arc_ids[&(v, u)];
                    [(arc_id_uv, 0), (arc_id_vu, 0)]
                }));
                updates_map.extend(updates);
                updater.apply(&mut metric, &updates_map);
            }
        }

        // Dedup + remove terminals.
        let mut seen = IntSet::from_iter(pairs.iter().flat_map(|&(s, t)| [s, t]));
        ordered_removables
            .into_iter()
            .map(|idx| idx as usize)
            .filter(|&idx| seen.insert(idx))
            .collect()
    }

    pub fn greedy_shortest_shared_paths_dbg(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        if pairs.is_empty() {
            return Vec::new();
        }

        let mut active_pairs = pairs.to_owned();

        let mut metric = CCHMetric::new(&self.cch, self.weights.clone());
        let mut updater = CCHMetricPartialUpdater::new(&self.cch);

        let mut ordered_removables: Vec<u32> = Vec::with_capacity(self.exploration_data.num_nodes);

        let mut updates_map = IntMap::with_capacity_and_hasher(
            self.exploration_data.ref_graph.edge_count(),
            BuildNoHashHasher::default(),
        );

        while !active_pairs.is_empty() {
            let pairs_vec: Vec<_> = active_pairs.iter().copied().collect();
            self.rk_log_pair_weights(&pairs_vec, &metric);

            let mut query = CCHQuery::new(&metric);

            let (i, pair, weight, path) = active_pairs
                .iter()
                .enumerate()
                .filter_map(|(i, &(s, t))| {
                    self.routerkit_path(&mut query, s, t)
                        .map(|(p, w)| (i, (s, t), w, p))
                })
                .min_by_key(|(_, _, w, _)| *w)
                .expect("at least one pair");

            self.rk_log_selected_pair(pair, weight);
            self.rk_log_selected_path(&path);

            active_pairs.swap_remove(i);
            ordered_removables.extend_from_slice(&path);

            self.rk_log_augmented_edges(&path);

            updates_map.clear();
            let mut updates = Vec::with_capacity(path.len() * 2);
            updates.extend(path.windows(2).flat_map(|w| {
                let u = w[0];
                let v = w[1];
                let arc_uv = self.arc_ids[&(u, v)];
                let arc_vu = self.arc_ids[&(v, u)];
                [(arc_uv, 0), (arc_vu, 0)]
            }));
            updates_map.extend(updates);
            updater.apply(&mut metric, &updates_map);
        }

        let mut seen = IntSet::default();
        ordered_removables
            .into_iter()
            .map(|idx| idx as usize)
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

        let router = RoutingKitRouter::new(None);
        let metric = CCHMetric::new(&router.cch, router.weights.clone());

        let idx_to_wp = router.exploration_data.index_to_waypoint.clone();
        let num_nodes = router.exploration_data.num_nodes;

        let mut rng = StdRng::seed_from_u64(9999);

        for _ in 0..100 {
            let s_idx = rng.random_range(0..num_nodes);
            let t_idx = rng.random_range(0..num_nodes);

            let s_wp = idx_to_wp[&s_idx];
            let t_wp = idx_to_wp[&t_idx];

            let router_path = router.query_wp(&metric, s_wp, t_wp);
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

        let mut test_router = RoutingKitRouter::new(None);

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

        let mut router = RoutingKitRouter::new(None);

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
