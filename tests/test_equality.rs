// test_equality.rs

use exploration_cch::common::ExplorationData;
use exploration_cch::dials::DialsRouter;
use exploration_cch::dijkstra::DijkstraRouter;
use exploration_cch::fast_path::FastPathsRouter;
use exploration_cch::router_kit::RoutingKitRouter;

#[test]
/// NOTE: It is expected that the routers produce different results because they are approximations
/// and each searches the search space in a different order so when the zero-weight augmentation
/// is applied the results can differ.
/// As such this is more of a _verbose_ debugging tool than anything else when the _dbg functions
/// are used.
fn test_equality() {
    let ed = ExplorationData::load_from_json(None);

    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut dials_router = DialsRouter::new(None);
    let mut fp_router = FastPathsRouter::new(None);
    let mut rk_router = RoutingKitRouter::new(None);

    let pairs = dijkstra_router.exploration_data.generate_pairs(30, None);
    // let pairs = vec![(708, 717)];
    let idx_pairs_vec: Vec<(usize, usize)> = pairs
        .iter()
        .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
        .collect();
    println!("*** test pair waypoints: {:?}", pairs);
    println!("idx_pairs_vec: {idx_pairs_vec:?}");

    let dijkstra_result = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs_vec);
    let dials_result = dials_router.greedy_shortest_shared_paths(&idx_pairs_vec);
    let fp_result = fp_router.greedy_shortest_shared_paths(&idx_pairs_vec);
    let rk_result = rk_router.greedy_shortest_shared_paths(&idx_pairs_vec);

    // let dijkstra_result = dijkstra_router.greedy_shortest_shared_paths_dbg(&idx_pairs_vec);
    // let dials_result = dials_router.greedy_shortest_shared_paths_dbg(&idx_pairs_vec);
    // let fp_result = fp_router.greedy_shortest_shared_paths_dbg(&idx_pairs_vec);
    // let rk_result = rk_router.greedy_shortest_shared_paths_dbg(&idx_pairs_vec);

    let dijkstra_is_connected = ed.all_have_paths(&dijkstra_result, &idx_pairs_vec);
    let dials_is_connected = ed.all_have_paths(&dials_result, &idx_pairs_vec);
    let fp_is_connected = ed.all_have_paths(&fp_result, &idx_pairs_vec);
    let rk_is_connected = ed.all_have_paths(&rk_result, &idx_pairs_vec);

    assert!(dijkstra_is_connected);
    assert!(dials_is_connected);
    assert!(fp_is_connected);
    assert!(rk_is_connected);

    let dijkstra_cost = ed
        .index_to_weight_many(&dijkstra_result)
        .iter()
        .sum::<usize>();
    let dials_cost = ed.index_to_weight_many(&dials_result).iter().sum::<usize>();
    let fp_cost = ed.index_to_weight_many(&fp_result).iter().sum::<usize>();
    let rk_cost = ed.index_to_weight_many(&rk_result).iter().sum::<usize>();

    fn report(ed: &ExplorationData, a_name: &str, a_res: &[usize], b_name: &str, b_res: &[usize]) {
        println!("------");
        let a_res_wp = ed.index_to_waypoint_many(a_res);
        let b_res_wp = ed.index_to_waypoint_many(b_res);
        println!(
            "{} visited {} waypoints: {:?}",
            a_name,
            a_res.len(),
            a_res_wp
        );
        println!(
            "{} visited {} waypoints: {:?}",
            b_name,
            b_res.len(),
            b_res_wp
        );
    }

    if dijkstra_cost < dials_cost {
        report(&ed, "dijkstra", &dijkstra_result, "dials", &dials_result);
    }
    if dijkstra_cost < fp_cost {
        report(&ed, "dijkstra", &dijkstra_result, "fp", &fp_result);
    }
    if dijkstra_cost < rk_cost {
        report(&ed, "dijkstra", &dijkstra_result, "rk", &rk_result);
    }

    assert!(dijkstra_cost >= dials_cost);
    assert!(dijkstra_cost >= fp_cost);
    assert!(dijkstra_cost >= rk_cost);
}
