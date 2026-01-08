// test_equality.rs

use std::collections::HashMap;

use exploration_cch::common::ExplorationData;
use exploration_cch::dials_bidir_directed::DialsBiDirDirectedRouter;
use exploration_cch::dials_bidir_directed_dst::DialsBiDirDirectedDSTRouter;
use exploration_cch::dials_bidir_nodeweighted::DialsBiDirNodeWeightedRouter;
use exploration_cch::dials_bidir_undirected::DialsBiDirUndirectedRouter;
use exploration_cch::dials_undirected::DialsUndirectedRouter;
use exploration_cch::dijkstra::DijkstraRouter;
use exploration_cch::fast_path::FastPathsRouter;
use exploration_cch::routing_kit::RoutingKitRouter;

use exploration_cch::dials_bidir_hybrid::NewDialsBiDirUndirectedRouter;
use exploration_cch::new_common::ExplorationData as NewExplorationData;

const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 8] = [5, 10, 50, 75, 100, 125, 150, 175];

#[test]
/// NOTE: It is expected that the routers produce different results because they are approximations
/// and each searches the search space in a different order so when the zero-weight augmentation
/// is applied the results can differ.
/// As such this is more of an analysis tool than a test
fn test_equality() {
    let ed = ExplorationData::load_from_json(None);
    let new_ed = NewExplorationData::load_from_json(None);

    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut dials_router = DialsUndirectedRouter::new(None);
    let mut dials_bidir_router = DialsBiDirUndirectedRouter::new(None);
    let mut dials_bidir_directed_router = DialsBiDirDirectedRouter::new(None);
    let mut dials_bidir_directed_dst_router = DialsBiDirDirectedDSTRouter::new(None);
    let mut dials_nw_bidir_pd_router = DialsBiDirNodeWeightedRouter::new(None);
    let mut fp_router = FastPathsRouter::new(None);
    let mut rk_router = RoutingKitRouter::new(None);

    let mut new_dials_bidir_undirected_router = NewDialsBiDirUndirectedRouter::new(None);

    let mut rank_results = HashMap::with_capacity(5);
    for str in [
        "dijkstra",
        "dials_undirected",
        "dials_bidir_undirected",
        "dials_bidir_directed",
        "dials_bidir_directed_dst",
        "dials_bidir_nodeweighted",
        "fast_paths",
        "routing_kit",
        "new_dials_bidir_undirected",
    ] {
        rank_results.insert(str.to_string(), Vec::new());
    }

    for &pair_count in TEST_ARGS_FOR_PAIR_COUNTS.iter() {
        println!("*** pair count: {pair_count}");
        let pairs = ed.generate_pairs(pair_count, false, None);
        let idx_pairs_vec: Vec<(usize, usize)> = pairs
            .iter()
            .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
            .collect();
        // println!("*** test pair waypoints: {:?}", pairs);
        // println!("idx_pairs_vec: {idx_pairs_vec:?}");

        let dijkstra_result = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_result = dials_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_result = dials_bidir_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_directed_result =
            dials_bidir_directed_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_directed_dst_result =
            dials_bidir_directed_dst_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_nw_bidir_pd_result =
            dials_nw_bidir_pd_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let fp_result = fp_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let rk_result = rk_router.greedy_shortest_shared_paths(&idx_pairs_vec);

        let new_dials_bidir_undirected_result =
            new_dials_bidir_undirected_router.greedy_shortest_shared_paths(&idx_pairs_vec);

        let dijkstra_is_connected = ed.all_have_paths(&dijkstra_result, &idx_pairs_vec);
        let dials_is_connected = ed.all_have_paths(&dials_result, &idx_pairs_vec);
        let dials_bidir_is_connected = ed.all_have_paths(&dials_bidir_result, &idx_pairs_vec);
        let dials_bidir_directed_is_connected =
            ed.all_have_paths(&dials_bidir_directed_result, &idx_pairs_vec);
        let dials_bidir_directed_dst_is_connected =
            ed.all_have_paths(&dials_bidir_directed_dst_result, &idx_pairs_vec);
        let dials_nw_bidir_pd_is_connected =
            ed.all_have_paths(&dials_nw_bidir_pd_result, &idx_pairs_vec);
        let fp_is_connected = ed.all_have_paths(&fp_result, &idx_pairs_vec);
        let rk_is_connected = ed.all_have_paths(&rk_result, &idx_pairs_vec);

        let new_dials_bidir_undirected_is_connected =
            new_ed.all_have_paths(&new_dials_bidir_undirected_result, &idx_pairs_vec);

        assert!(dijkstra_is_connected);
        assert!(dials_is_connected);
        assert!(dials_bidir_is_connected);
        assert!(dials_bidir_directed_is_connected);
        assert!(dials_bidir_directed_dst_is_connected);
        assert!(dials_nw_bidir_pd_is_connected);
        assert!(fp_is_connected);
        assert!(rk_is_connected);

        assert!(new_dials_bidir_undirected_is_connected);

        let dijkstra_cost = ed
            .index_to_weight_many(&dijkstra_result)
            .iter()
            .sum::<usize>();
        let dials_cost = ed.index_to_weight_many(&dials_result).iter().sum::<usize>();
        let dials_bidir_cost = ed
            .index_to_weight_many(&dials_bidir_result)
            .iter()
            .sum::<usize>();
        let dials_bidir_directed_cost = ed
            .index_to_weight_many(&dials_bidir_directed_result)
            .iter()
            .sum::<usize>();
        let dials_bidir_directed_dst_cost = ed
            .index_to_weight_many(&dials_bidir_directed_dst_result)
            .iter()
            .sum::<usize>();
        let dials_nw_bidir_pd_cost = ed
            .index_to_weight_many(&dials_nw_bidir_pd_result)
            .iter()
            .sum::<usize>();
        let fp_cost = ed.index_to_weight_many(&fp_result).iter().sum::<usize>();
        let rk_cost = ed.index_to_weight_many(&rk_result).iter().sum::<usize>();

        let new_dials_bidir_undirected_cost = new_ed
            .index_to_weight_many(&new_dials_bidir_undirected_result)
            .iter()
            .sum::<u32>() as usize;

        rank_results
            .entry("dijkstra".to_string())
            .and_modify(|v| v.push(dijkstra_cost))
            .or_insert(vec![dijkstra_cost]);
        rank_results
            .entry("dials_bidir_undirected".to_string())
            .and_modify(|v| v.push(dials_cost))
            .or_insert(vec![dials_cost]);
        rank_results
            .entry("dials_bidir".to_string())
            .and_modify(|v| v.push(dials_bidir_cost))
            .or_insert(vec![dials_bidir_cost]);
        rank_results
            .entry("dials_bidir_directed".to_string())
            .and_modify(|v| v.push(dials_bidir_directed_cost))
            .or_insert(vec![dials_bidir_directed_cost]);
        rank_results
            .entry("dials_bidir_directed_dst".to_string())
            .and_modify(|v| v.push(dials_bidir_directed_dst_cost))
            .or_insert(vec![dials_bidir_directed_dst_cost]);
        rank_results
            .entry("dials_bidir_nodeweighted".to_string())
            .and_modify(|v| v.push(dials_nw_bidir_pd_cost))
            .or_insert(vec![dials_nw_bidir_pd_cost]);
        rank_results
            .entry("fast_paths".to_string())
            .and_modify(|v| v.push(fp_cost))
            .or_insert(vec![fp_cost]);
        rank_results
            .entry("routing_kit".to_string())
            .and_modify(|v| v.push(rk_cost))
            .or_insert(vec![rk_cost]);

        rank_results
            .entry("new_dials_bidir_undirected".to_string())
            .and_modify(|v| v.push(new_dials_bidir_undirected_cost))
            .or_insert(vec![new_dials_bidir_undirected_cost]);
    }

    println!("rank_results:");
    for result in rank_results {
        println!("{result:?}");
    }
}
