// test_approximation_costs.rs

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

use exploration_cch::dials_bidir_hybrid::DialsBiDirHybridRouter;
use exploration_cch::new_common::ExplorationData as NewExplorationData;

// NOTE: Keep this around for historical comparison
// const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 8] = [5, 10, 50, 75, 100, 125, 150, 175];

#[test]
/// NOTE: It is expected that the routers produce different results because they are approximations
/// and each searches the search space in a different order so when the zero-weight augmentation
/// is applied the results can differ.
/// As such this is more of an analysis tool than a test
fn test_approximation_costs_seeded() {
    let ed = ExplorationData::load_from_json(None);
    let new_ed = NewExplorationData::load_from_json(None);

    let mut dials_bidir_directed_router = DialsBiDirDirectedRouter::new(None);
    let mut dials_bidir_directed_dst_router = DialsBiDirDirectedDSTRouter::new(None);
    let mut dials_bidir_hybrid_router = DialsBiDirHybridRouter::new(None);
    let mut dials_bidir_nodeweighted_router = DialsBiDirNodeWeightedRouter::new(None);
    let mut dials_bidir_undirected_router = DialsBiDirUndirectedRouter::new(None);
    let mut dials_undirected_router = DialsUndirectedRouter::new(None);
    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut fastpaths_router = FastPathsRouter::new(None);
    let mut routingkit_router = RoutingKitRouter::new(None);

    let mut rank_results = HashMap::with_capacity(5);
    for str in [
        "dials_bidir_directed",
        "dials_bidir_directed_dst",
        "dials_bidir_hybrid",
        "dials_bidir_nodeweighted",
        "dials_bidir_undirected",
        "dials_undirected",
        "dijkstra",
        "fastpaths",
        "routingkit",
    ] {
        rank_results.insert(str.to_string(), Vec::new());
    }

    let mut any_failures = false;
    for pair_count in (5..=200).step_by(5) {
        println!("*** pair count: {pair_count}");
        let allow_super_root = false;
        let min_distance = Some(1);
        let pairs = ed.generate_wp_pairs_seeded(pair_count, allow_super_root, min_distance);
        let idx_pairs_vec: Vec<(usize, usize)> = pairs
            .iter()
            .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
            .collect();

        let dials_bidir_directed_result =
            dials_bidir_directed_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_directed_dst_result =
            dials_bidir_directed_dst_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_hybrid_result =
            dials_bidir_hybrid_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_nodeweighted_result =
            dials_bidir_nodeweighted_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_undirected_result =
            dials_bidir_undirected_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_undirected_result =
            dials_undirected_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dijkstra_result = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let fastpaths_result = fastpaths_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let routingkit_result = routingkit_router.greedy_shortest_shared_paths(&idx_pairs_vec);

        let dials_bidir_directed_is_connected =
            ed.all_have_paths(&dials_bidir_directed_result, &idx_pairs_vec);
        let dials_bidir_directed_dst_is_connected =
            ed.all_have_paths(&dials_bidir_directed_dst_result, &idx_pairs_vec);
        let dials_bidir_hybrid_is_connected =
            new_ed.all_have_paths(&dials_bidir_hybrid_result, &idx_pairs_vec);
        let dials_bidir_nodeweighted_is_connected =
            ed.all_have_paths(&dials_bidir_nodeweighted_result, &idx_pairs_vec);
        let dials_bidir_undirected_is_connected =
            ed.all_have_paths(&dials_bidir_undirected_result, &idx_pairs_vec);
        let dials_undirected_is_connected =
            ed.all_have_paths(&dials_undirected_result, &idx_pairs_vec);
        let dijkstra_is_connected = ed.all_have_paths(&dijkstra_result, &idx_pairs_vec);
        let fastpaths_is_connected = ed.all_have_paths(&fastpaths_result, &idx_pairs_vec);
        let routingkit_is_connected = ed.all_have_paths(&routingkit_result, &idx_pairs_vec);

        let all_connected = true
            && dials_bidir_directed_is_connected
            && dials_bidir_directed_dst_is_connected
            && dials_bidir_hybrid_is_connected
            && dials_bidir_nodeweighted_is_connected
            && dials_bidir_undirected_is_connected
            && dials_undirected_is_connected
            && dijkstra_is_connected
            && fastpaths_is_connected
            && routingkit_is_connected
            && true;
        if !all_connected {
            any_failures = true;
            println!("*** Failure using pairs: {pairs:?}");
        }

        if !dials_bidir_directed_is_connected {
            println!("*** dials_bidir_directed not connected");
        }
        if !dials_bidir_directed_dst_is_connected {
            println!("*** dials_bidir_directed_dst not connected");
        }
        if !dials_bidir_hybrid_is_connected {
            println!("*** dials_bidir_hybrid not connected");
        }
        if !dials_bidir_nodeweighted_is_connected {
            println!("*** dials_nw_bidir_pd not connected");
        }
        if !dials_undirected_is_connected {
            println!("*** dials not connected");
        }
        if !dials_bidir_undirected_is_connected {
            println!("*** dials_bidir not connected");
        }
        if !dijkstra_is_connected {
            println!("*** dijkstra not connected");
        }
        if !fastpaths_is_connected {
            println!("*** fp not connected");
        }
        if !routingkit_is_connected {
            println!("*** rk not connected");
        }

        let dijkstra_cost = ed
            .index_to_weight_many(&dijkstra_result)
            .iter()
            .sum::<usize>();
        let dials_cost = ed
            .index_to_weight_many(&dials_undirected_result)
            .iter()
            .sum::<usize>();
        let dials_bidir_cost = ed
            .index_to_weight_many(&dials_bidir_undirected_result)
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
            .index_to_weight_many(&dials_bidir_nodeweighted_result)
            .iter()
            .sum::<usize>();
        let fp_cost = ed
            .index_to_weight_many(&fastpaths_result)
            .iter()
            .sum::<usize>();
        let rk_cost = ed
            .index_to_weight_many(&routingkit_result)
            .iter()
            .sum::<usize>();

        let dials_bidir_hybrid_cost = new_ed
            .index_to_weight_many(&dials_bidir_hybrid_result)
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
            .entry("dials_bidir_hybrid".to_string())
            .and_modify(|v| v.push(dials_bidir_hybrid_cost))
            .or_insert(vec![dials_bidir_hybrid_cost]);
    }

    println!("rank_results:");
    for result in rank_results {
        let result_sum: usize = result.1.iter().sum();
        println!("{}: {:?} ({})", result.0, result.1, result_sum);
    }

    assert!(!any_failures);
}

#[test]
/// NOTE: It is expected that the routers produce different results because they are approximations
/// and each searches the search space in a different order so when the zero-weight augmentation
/// is applied the results can differ.
/// As such this is more of an analysis tool than a test
fn test_approximations_costs_random() {
    let ed = ExplorationData::load_from_json(None);
    let new_ed = NewExplorationData::load_from_json(None);

    let mut dials_bidir_directed_router = DialsBiDirDirectedRouter::new(None);
    let mut dials_bidir_directed_dst_router = DialsBiDirDirectedDSTRouter::new(None);
    let mut dials_bidir_hybrid_router = DialsBiDirHybridRouter::new(None);
    let mut dials_bidir_nodeweighted_router = DialsBiDirNodeWeightedRouter::new(None);
    let mut dials_bidir_undirected_router = DialsBiDirUndirectedRouter::new(None);
    let mut dials_undirected_router = DialsUndirectedRouter::new(None);
    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut fastpaths_router = FastPathsRouter::new(None);
    let mut routingkit_router = RoutingKitRouter::new(None);

    let mut rank_results = HashMap::with_capacity(5);
    for str in [
        "dials_bidir_directed",
        "dials_bidir_directed_dst",
        "dials_bidir_hybrid",
        "dials_bidir_nodeweighted",
        "dials_bidir_undirected",
        "dials_undirected",
        "dijkstra",
        "fastpaths",
        "routingkit",
    ] {
        rank_results.insert(str.to_string(), Vec::new());
    }

    let mut any_failures = false;
    for pair_count in (5..=200).step_by(5) {
        println!("*** pair count: {pair_count}");
        let allow_super_root = false;
        let min_distance = Some(1);
        let pairs = ed.generate_wp_pairs_random(pair_count, allow_super_root, min_distance);
        let idx_pairs_vec: Vec<(usize, usize)> = pairs
            .iter()
            .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
            .collect();

        let dials_bidir_directed_result =
            dials_bidir_directed_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_directed_dst_result =
            dials_bidir_directed_dst_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_hybrid_result =
            dials_bidir_hybrid_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_nodeweighted_result =
            dials_bidir_nodeweighted_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_bidir_undirected_result =
            dials_bidir_undirected_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_undirected_result =
            dials_undirected_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dijkstra_result = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let fastpaths_result = fastpaths_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let routingkit_result = routingkit_router.greedy_shortest_shared_paths(&idx_pairs_vec);

        let dials_bidir_directed_is_connected =
            ed.all_have_paths(&dials_bidir_directed_result, &idx_pairs_vec);
        let dials_bidir_directed_dst_is_connected =
            ed.all_have_paths(&dials_bidir_directed_dst_result, &idx_pairs_vec);
        let dials_bidir_hybrid_is_connected =
            new_ed.all_have_paths(&dials_bidir_hybrid_result, &idx_pairs_vec);
        let dials_bidir_nodeweighted_is_connected =
            ed.all_have_paths(&dials_bidir_nodeweighted_result, &idx_pairs_vec);
        let dials_bidir_undirected_is_connected =
            ed.all_have_paths(&dials_bidir_undirected_result, &idx_pairs_vec);
        let dials_undirected_is_connected =
            ed.all_have_paths(&dials_undirected_result, &idx_pairs_vec);
        let dijkstra_is_connected = ed.all_have_paths(&dijkstra_result, &idx_pairs_vec);
        let fastpaths_is_connected = ed.all_have_paths(&fastpaths_result, &idx_pairs_vec);
        let routingkit_is_connected = ed.all_have_paths(&routingkit_result, &idx_pairs_vec);

        let all_connected = true
            && dials_bidir_directed_is_connected
            && dials_bidir_directed_dst_is_connected
            && dials_bidir_hybrid_is_connected
            && dials_bidir_nodeweighted_is_connected
            && dials_bidir_undirected_is_connected
            && dials_undirected_is_connected
            && dijkstra_is_connected
            && fastpaths_is_connected
            && routingkit_is_connected
            && true;
        if !all_connected {
            any_failures = true;
            println!("*** Failure using pairs: {pairs:?}");
        }

        if !dials_bidir_directed_is_connected {
            println!("*** dials_bidir_directed not connected");
        }
        if !dials_bidir_directed_dst_is_connected {
            println!("*** dials_bidir_directed_dst not connected");
        }
        if !dials_bidir_hybrid_is_connected {
            println!("*** dials_bidir_hybrid not connected");
        }
        if !dials_bidir_nodeweighted_is_connected {
            println!("*** dials_nw_bidir_pd not connected");
        }
        if !dials_undirected_is_connected {
            println!("*** dials not connected");
        }
        if !dials_bidir_undirected_is_connected {
            println!("*** dials_bidir not connected");
        }
        if !dijkstra_is_connected {
            println!("*** dijkstra not connected");
        }
        if !fastpaths_is_connected {
            println!("*** fp not connected");
        }
        if !routingkit_is_connected {
            println!("*** rk not connected");
        }

        let dijkstra_cost = ed
            .index_to_weight_many(&dijkstra_result)
            .iter()
            .sum::<usize>();
        let dials_cost = ed
            .index_to_weight_many(&dials_undirected_result)
            .iter()
            .sum::<usize>();
        let dials_bidir_cost = ed
            .index_to_weight_many(&dials_bidir_undirected_result)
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
            .index_to_weight_many(&dials_bidir_nodeweighted_result)
            .iter()
            .sum::<usize>();
        let fp_cost = ed
            .index_to_weight_many(&fastpaths_result)
            .iter()
            .sum::<usize>();
        let rk_cost = ed
            .index_to_weight_many(&routingkit_result)
            .iter()
            .sum::<usize>();

        let dials_bidir_hybrid_cost = new_ed
            .index_to_weight_many(&dials_bidir_hybrid_result)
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
            .entry("dials_bidir_hybrid".to_string())
            .and_modify(|v| v.push(dials_bidir_hybrid_cost))
            .or_insert(vec![dials_bidir_hybrid_cost]);
    }

    println!("rank_results:");
    for result in rank_results {
        let result_sum: usize = result.1.iter().sum();
        println!("{}: {:?} ({})", result.0, result.1, result_sum);
    }

    assert!(!any_failures);
}
