// test_approximation_costs.rs

// NOTE: It is expected that the routers produce different results because they are approximations
// and each searches the search space in a different order so when the zero-weight augmentation
// is applied the results can differ.
// As such this is more of an analysis tool than a test

use std::collections::HashMap;

use exploration_cch::common::ExplorationData;
use exploration_cch::dials_bidir_directed::DialsBiDirDirectedRouter;
use exploration_cch::dials_bidir_directed_dst::DialsBiDirDirectedDSTRouter;
use exploration_cch::dials_bidir_nodeweighted::DialsBiDirNodeWeightedRouter;
use exploration_cch::dijkstra::DijkstraRouter;
use exploration_cch::fast_path::FastPathsRouter;
use exploration_cch::routing_kit::RoutingKitRouter;

use exploration_cch::dials_bidir_hybrid::DialsBiDirHybridRouter;
use exploration_cch::dials_hybrid_reduced::DialsBiDirHybridRouter as DialsBiDirHybridRouterReduced;
use exploration_cch::dials_hybrid_reduced_dst_active::DialsBiDirHybridRouter as DialsBiDirHybridRouterReducedActive;
use exploration_cch::dials_hybrid_reduced_dst_chrono::DialsBiDirHybridRouter as DialsBiDirHybridRouterReducedChrono;

use exploration_cch::new_common::ExplorationData as NewExplorationData;

fn run_test<F>(label: &str, gen_pairs: F)
where
    F: Fn(&mut NewExplorationData, usize) -> Vec<(usize, usize)>,
{
    let ed = ExplorationData::load_from_json(None);
    let mut new_ed = NewExplorationData::load_from_json(None);

    let mut dials_bidir_directed_router = DialsBiDirDirectedRouter::new(None);
    let mut dials_bidir_directed_dst_router = DialsBiDirDirectedDSTRouter::new(None);
    let mut dials_bidir_hybrid_router = DialsBiDirHybridRouter::new(None);
    let mut dials_hybrid_reduced_router = DialsBiDirHybridRouterReduced::new(None);
    let mut dials_hybrid_reduced_active_router = DialsBiDirHybridRouterReducedActive::new(None);
    let mut dials_hybrid_reduced_chrono_router = DialsBiDirHybridRouterReducedChrono::new(None);
    let mut dials_bidir_nodeweighted_router = DialsBiDirNodeWeightedRouter::new(None);
    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut fastpaths_router = FastPathsRouter::new(None);
    let mut routingkit_router = RoutingKitRouter::new(None);

    let mut rank_results = HashMap::new();
    for name in [
        "dials_bidir_directed",
        "dials_bidir_directed_dst",
        "dials_bidir_hybrid",
        "dials_hybrid_reduced",
        "dials_hybrid_reduced_active",
        "dials_hybrid_reduced_chrono",
        "dials_bidir_nodeweighted",
        "dijkstra",
        "fastpaths",
        "routingkit",
    ] {
        rank_results.insert(name.to_string(), Vec::new());
    }

    let mut any_failures = false;

    for pair_count in (5usize..=300).step_by(5) {
        println!("*** pair count: {pair_count}");

        let wp_pairs = gen_pairs(&mut new_ed, pair_count);
        let idx_pairs: Vec<(usize, usize)> = wp_pairs
            .iter()
            .map(|(a, b)| (ed.waypoint_to_index[a], ed.waypoint_to_index[b]))
            .collect();

        let r1 = dials_bidir_directed_router.greedy_shortest_shared_paths(&idx_pairs);
        let r2 = dials_bidir_directed_dst_router.greedy_shortest_shared_paths(&idx_pairs);
        let r3 = dials_bidir_hybrid_router.greedy_shortest_shared_paths(&idx_pairs);
        let r4 = dials_hybrid_reduced_router.greedy_shortest_shared_paths(&idx_pairs);
        let r5 = dials_hybrid_reduced_active_router.greedy_shortest_shared_paths(&idx_pairs);
        let r6 = dials_hybrid_reduced_chrono_router.greedy_shortest_shared_paths(&idx_pairs);
        let r7 = dials_bidir_nodeweighted_router.greedy_shortest_shared_paths(&idx_pairs);
        let r8 = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs);
        let r9 = fastpaths_router.greedy_shortest_shared_paths(&idx_pairs);
        let r10 = routingkit_router.greedy_shortest_shared_paths(&idx_pairs);

        let c1 = ed.all_have_paths(&r1, &idx_pairs);
        let c2 = ed.all_have_paths(&r2, &idx_pairs);
        let c3 = new_ed.all_have_paths(&r3, &idx_pairs);
        let c4 = new_ed.all_have_paths(&r4, &idx_pairs);
        let c5 = new_ed.all_have_paths(&r5, &idx_pairs);
        let c6 = new_ed.all_have_paths(&r6, &idx_pairs);
        let c7 = ed.all_have_paths(&r7, &idx_pairs);
        let c8 = ed.all_have_paths(&r8, &idx_pairs);
        let c9 = ed.all_have_paths(&r9, &idx_pairs);
        let c10 = ed.all_have_paths(&r10, &idx_pairs);

        let mut all_connected = true;

        macro_rules! check {
            ($cond:expr, $name:expr) => {{
                if !$cond {
                    println!("*** {name} not connected", name = $name);
                    all_connected = false;
                }
            }};
        }

        check!(c1, "dials_bidir_directed");
        check!(c2, "dials_bidir_directed_dst");
        check!(c3, "dials_bidir_hybrid");
        check!(c4, "dials_hybrid_reduced");
        check!(c5, "dials_hybrid_reduced_active");
        check!(c6, "dials_hybrid_reduced_chrono");
        check!(c7, "dials_bidir_nodeweighted");
        check!(c8, "dijkstra");
        check!(c9, "fastpaths");
        check!(c10, "routingkit");

        if !all_connected {
            any_failures = true;
            println!("*** Failure using pairs: {wp_pairs:?}");
        }

        macro_rules! cost {
            ($ed:expr, $res:expr) => {
                $ed.index_to_weight_many(&$res).iter().sum::<usize>()
            };
        }

        rank_results
            .get_mut("dials_bidir_directed")
            .unwrap()
            .push(cost!(ed, r1));
        rank_results
            .get_mut("dials_bidir_directed_dst")
            .unwrap()
            .push(cost!(ed, r2));
        rank_results
            .get_mut("dials_bidir_hybrid")
            .unwrap()
            .push(new_ed.index_to_weight_many(&r3).iter().sum::<u32>() as usize);
        rank_results
            .get_mut("dials_hybrid_reduced")
            .unwrap()
            .push(new_ed.index_to_weight_many(&r4).iter().sum::<u32>() as usize);
        rank_results
            .get_mut("dials_hybrid_reduced_active")
            .unwrap()
            .push(new_ed.index_to_weight_many(&r5).iter().sum::<u32>() as usize);
        rank_results
            .get_mut("dials_hybrid_reduced_chrono")
            .unwrap()
            .push(new_ed.index_to_weight_many(&r6).iter().sum::<u32>() as usize);
        rank_results
            .get_mut("dials_bidir_nodeweighted")
            .unwrap()
            .push(cost!(ed, r7));
        rank_results
            .get_mut("dijkstra")
            .unwrap()
            .push(cost!(ed, r8));
        rank_results
            .get_mut("fastpaths")
            .unwrap()
            .push(cost!(ed, r9));
        rank_results
            .get_mut("routingkit")
            .unwrap()
            .push(cost!(ed, r10));
    }

    println!("=== {label} ===");
    for (name, costs) in rank_results {
        let sum: usize = costs.iter().sum();
        println!("{name}: {:?} ({sum})", costs);
    }

    assert!(!any_failures);
}

fn run_test_super_root<F>(label: &str, gen_pairs: F)
where
    F: Fn(&mut NewExplorationData, usize) -> Vec<(usize, usize)>,
{
    let ed = ExplorationData::load_from_json(None);
    let mut new_ed = NewExplorationData::load_from_json(None);

    let mut dials_bidir_directed_router = DialsBiDirDirectedRouter::new(None);
    let mut dials_bidir_directed_dst_router = DialsBiDirDirectedDSTRouter::new(None);
    let mut dials_bidir_hybrid_router = DialsBiDirHybridRouter::new(None);
    let mut dials_hybrid_reduced_router = DialsBiDirHybridRouterReduced::new(None);
    let mut dials_hybrid_reduced_active_router = DialsBiDirHybridRouterReducedActive::new(None);
    let mut dials_hybrid_reduced_chrono_router = DialsBiDirHybridRouterReducedChrono::new(None);
    let mut dials_bidir_nodeweighted_router = DialsBiDirNodeWeightedRouter::new(None);
    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut fastpaths_router = FastPathsRouter::new(None);
    let mut routingkit_router = RoutingKitRouter::new(None);

    let mut rank_results = HashMap::new();
    for name in [
        "dials_bidir_directed",
        "dials_bidir_directed_dst",
        "dials_bidir_hybrid",
        "dials_hybrid_reduced",
        "dials_hybrid_reduced_active",
        "dials_hybrid_reduced_chrono",
        "dials_bidir_nodeweighted",
        "dijkstra",
        "fastpaths",
        "routingkit",
    ] {
        rank_results.insert(name.to_string(), Vec::new());
    }

    let mut any_failures = false;

    for pair_count in (285usize..300).step_by(5) {
        println!("*** pair count: {pair_count}");

        let wp_pairs = gen_pairs(&mut new_ed, pair_count);
        let idx_pairs: Vec<(usize, usize)> = wp_pairs
            .iter()
            .map(|(a, b)| (ed.waypoint_to_index[a], ed.waypoint_to_index[b]))
            .collect();

        let r1 = dials_bidir_directed_router.greedy_shortest_shared_paths(&idx_pairs);
        let r2 = dials_bidir_directed_dst_router.greedy_shortest_shared_paths(&idx_pairs);
        let r3 = dials_bidir_hybrid_router.greedy_shortest_shared_paths(&idx_pairs);
        let r4 = dials_hybrid_reduced_router.greedy_shortest_shared_paths(&idx_pairs);
        let r5 = dials_hybrid_reduced_active_router.greedy_shortest_shared_paths(&idx_pairs);
        let r6 = dials_hybrid_reduced_chrono_router.greedy_shortest_shared_paths(&idx_pairs);
        let r7 = dials_bidir_nodeweighted_router.greedy_shortest_shared_paths(&idx_pairs);
        let r8 = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs);
        let r9 = fastpaths_router.greedy_shortest_shared_paths(&idx_pairs);
        let r10 = routingkit_router.greedy_shortest_shared_paths(&idx_pairs);

        let c1 = ed.all_have_paths(&r1, &idx_pairs);
        let c2 = ed.all_have_paths(&r2, &idx_pairs);
        let c3 = new_ed.all_have_paths(&r3, &idx_pairs);
        let c4 = new_ed.all_have_paths(&r4, &idx_pairs);
        let c5 = new_ed.all_have_paths(&r5, &idx_pairs);
        let c6 = new_ed.all_have_paths(&r6, &idx_pairs);
        let c7 = ed.all_have_paths(&r7, &idx_pairs);
        let c8 = ed.all_have_paths(&r8, &idx_pairs);
        let c9 = ed.all_have_paths(&r9, &idx_pairs);
        let c10 = ed.all_have_paths(&r10, &idx_pairs);

        let mut all_connected = true;

        macro_rules! check {
            ($cond:expr, $name:expr) => {{
                if !$cond {
                    println!("*** {name} not connected", name = $name);
                    all_connected = false;
                }
            }};
        }

        check!(c1, "dials_bidir_directed");
        check!(c2, "dials_bidir_directed_dst");
        check!(c3, "dials_bidir_hybrid");
        check!(c4, "dials_hybrid_reduced");
        check!(c5, "dials_hybrid_reduced_active");
        check!(c6, "dials_hybrid_reduced_chrono");
        check!(c7, "dials_bidir_nodeweighted");
        check!(c8, "dijkstra");
        check!(c9, "fastpaths");
        check!(c10, "routingkit");

        if !all_connected {
            any_failures = true;
            println!("*** Failure using pairs: {wp_pairs:?}");
        }

        macro_rules! cost {
            ($ed:expr, $res:expr) => {
                $ed.index_to_weight_many(&$res).iter().sum::<usize>()
            };
        }

        rank_results
            .get_mut("dials_bidir_directed")
            .unwrap()
            .push(cost!(ed, r1));
        rank_results
            .get_mut("dials_bidir_directed_dst")
            .unwrap()
            .push(cost!(ed, r2));
        rank_results
            .get_mut("dials_bidir_hybrid")
            .unwrap()
            .push(new_ed.index_to_weight_many(&r3).iter().sum::<u32>() as usize);
        rank_results
            .get_mut("dials_hybrid_reduced")
            .unwrap()
            .push(new_ed.index_to_weight_many(&r4).iter().sum::<u32>() as usize);
        rank_results
            .get_mut("dials_hybrid_reduced_active")
            .unwrap()
            .push(new_ed.index_to_weight_many(&r5).iter().sum::<u32>() as usize);
        rank_results
            .get_mut("dials_hybrid_reduced_chrono")
            .unwrap()
            .push(new_ed.index_to_weight_many(&r6).iter().sum::<u32>() as usize);
        rank_results
            .get_mut("dials_bidir_nodeweighted")
            .unwrap()
            .push(cost!(ed, r7));
        rank_results
            .get_mut("dijkstra")
            .unwrap()
            .push(cost!(ed, r8));
        rank_results
            .get_mut("fastpaths")
            .unwrap()
            .push(cost!(ed, r9));
        rank_results
            .get_mut("routingkit")
            .unwrap()
            .push(cost!(ed, r10));
    }

    println!("=== {label} ===");
    for (name, costs) in rank_results {
        let sum: usize = costs.iter().sum();
        println!("{name}: {:?} ({sum})", costs);
    }

    assert!(!any_failures);
}

#[test]
fn test_approximation_costs_seeded() {
    run_test("seeded", |new_ed, n| {
        new_ed.generate_wp_pairs_seeded(n, false, Some(1))
    });
}

// NOTE: dials_undirected failed a single test in each of two full runs 5..=300 step(5)
//       the first time at N=200 and the second at N=260.
#[test]
fn test_approximation_costs_random() {
    run_test("random", |new_ed, n| {
        new_ed.generate_wp_pairs_random(n, false, Some(1))
    });
}

#[test]
fn test_approximation_costs_seeded_with_super_root() {
    run_test_super_root("seeded", |new_ed, n| {
        new_ed.generate_wp_pairs_seeded(n, true, Some(1))
    });
}

// NOTE: dials_undirected failed a single test in each of two full runs 5..=300 step(5)
//       the first time at N=200 and the second at N=260.
#[test]
fn test_approximation_costs_random_with_super_root() {
    run_test_super_root("random", |new_ed, n| {
        new_ed.generate_wp_pairs_random(n, true, Some(1))
    });
}
