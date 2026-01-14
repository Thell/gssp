// test_approximation_costs.rs

// NOTE: It is expected that the routers produce different results because they are approximations
// and each searches the search space in a different order so when the zero-weight augmentation
// is applied the results can differ.
// As such this is more of an analysis tool than a test

use std::collections::HashMap;

use exploration_cch::dials_dst_active::DialsRouter as DialsActiveRouter;
use exploration_cch::dials_dst_chrono::DialsRouter as DialsChronoRouter;
use exploration_cch::dials_path_ordered::DialsRouter as DialsPathOrderedRouter;
use exploration_cch::dials_sorted::DialsRouter as DialsSortedRouter;
use exploration_cch::dijkstra::DijkstraRouter;
use exploration_cch::fast_path::FastPathsRouter;

use exploration_cch::common::ExplorationData;

fn run_test<F>(label: &str, gen_pairs: F)
where
    F: Fn(&mut ExplorationData, usize) -> Vec<(usize, usize)>,
{
    let mut ed = ExplorationData::load_from_json(None);

    let mut dials_active_router = DialsActiveRouter::new(None);
    let mut dials_chrono_router = DialsChronoRouter::new(None);
    let mut dials_path_ordered_router = DialsPathOrderedRouter::new(None);
    let mut dials_sorted_router = DialsSortedRouter::new(None);
    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut fastpaths_router = FastPathsRouter::new(None);

    let mut rank_results: HashMap<String, Vec<u32>> = HashMap::new();
    for name in [
        "dials_active",
        "dials_chrono",
        "dials_path_ordered",
        "dials_sorted",
        "dijkstra",
        "fastpaths",
    ] {
        rank_results.insert(name.to_string(), Vec::new());
    }

    let mut any_failures = false;

    for pair_count in (5usize..=300).step_by(5) {
        println!("*** pair count: {pair_count}");

        let wp_pairs = gen_pairs(&mut ed, pair_count);
        let idx_pairs: Vec<(usize, usize)> = wp_pairs
            .iter()
            .map(|(a, b)| (ed.waypoint_to_index[a], ed.waypoint_to_index[b]))
            .collect();

        let dials_active_result = dials_active_router.greedy_shortest_shared_paths(&idx_pairs);
        let dials_chrono_result = dials_chrono_router.greedy_shortest_shared_paths(&idx_pairs);
        let dials_path_ordered_result =
            dials_path_ordered_router.greedy_shortest_shared_paths(&idx_pairs);
        let dials_sorted_result = dials_sorted_router.greedy_shortest_shared_paths(&idx_pairs);
        let dijkstra_result = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs);
        let fastpaths_result = fastpaths_router.greedy_shortest_shared_paths(&idx_pairs);

        let dials_active_connected = ed.all_have_paths(&dials_active_result, &idx_pairs);
        let dials_chrono_connected = ed.all_have_paths(&dials_chrono_result, &idx_pairs);
        let dials_path_ordered_connected =
            ed.all_have_paths(&dials_path_ordered_result, &idx_pairs);
        let dials_sorted_connected = ed.all_have_paths(&dials_sorted_result, &idx_pairs);
        let djkstra_connected = ed.all_have_paths(&dijkstra_result, &idx_pairs);
        let fastpaths_connected = ed.all_have_paths(&fastpaths_result, &idx_pairs);

        let mut all_connected = true;

        macro_rules! check {
            ($cond:expr, $name:expr) => {{
                if !$cond {
                    println!("*** {name} not connected", name = $name);
                    all_connected = false;
                }
            }};
        }

        check!(dials_active_connected, "dials_active");
        check!(dials_chrono_connected, "dials_chrono");
        check!(dials_path_ordered_connected, "dials_path_ordered");
        check!(dials_sorted_connected, "dials_sorted");
        check!(djkstra_connected, "dijkstra");
        check!(fastpaths_connected, "fastpaths");

        if !all_connected {
            any_failures = true;
            println!("*** Failure using pairs: {wp_pairs:?}");
        }

        fn sum_index_weights(ed: &ExplorationData, idxs: &[usize]) -> u32 {
            ed.index_to_weight_many(idxs).iter().sum()
        }

        rank_results
            .get_mut("dials_active")
            .unwrap()
            .push(sum_index_weights(&ed, &dials_active_result));
        rank_results
            .get_mut("dials_chrono")
            .unwrap()
            .push(sum_index_weights(&ed, &dials_chrono_result));
        rank_results
            .get_mut("dials_path_ordered")
            .unwrap()
            .push(sum_index_weights(&ed, &dials_path_ordered_result));
        rank_results
            .get_mut("dials_sorted")
            .unwrap()
            .push(sum_index_weights(&ed, &dials_sorted_result));
        rank_results
            .get_mut("dijkstra")
            .unwrap()
            .push(sum_index_weights(&ed, &dijkstra_result));
        rank_results
            .get_mut("fastpaths")
            .unwrap()
            .push(sum_index_weights(&ed, &fastpaths_result));
    }

    println!("=== {label} ===");
    for (name, costs) in rank_results {
        let sum: u32 = costs.iter().sum();
        println!("{name}: {:?} ({sum})", costs);
    }

    assert!(!any_failures);
}

fn run_test_super_root<F>(label: &str, gen_pairs: F)
where
    F: Fn(&mut ExplorationData, usize) -> Vec<(usize, usize)>,
{
    let mut ed = ExplorationData::load_from_json(None);

    let mut dials_path_ordered_router = DialsPathOrderedRouter::new(None);
    let mut dials_sorted_router = DialsSortedRouter::new(None);
    let mut dials_active_router = DialsActiveRouter::new(None);
    let mut dials_chrono_router = DialsChronoRouter::new(None);
    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut fastpaths_router = FastPathsRouter::new(None);

    let mut rank_results: HashMap<String, Vec<u32>> = HashMap::new();
    for name in [
        "dials_active",
        "dials_chrono",
        "dials_path_ordered",
        "dials_sorted",
        "dijkstra",
        "fastpaths",
    ] {
        rank_results.insert(name.to_string(), Vec::new());
    }

    let mut any_failures = false;

    for pair_count in (5usize..300).step_by(5) {
        println!("*** pair count: {pair_count}");

        let wp_pairs = gen_pairs(&mut ed, pair_count);
        let idx_pairs: Vec<(usize, usize)> = wp_pairs
            .iter()
            .map(|(a, b)| (ed.waypoint_to_index[a], ed.waypoint_to_index[b]))
            .collect();

        let dials_active_result = dials_active_router.greedy_shortest_shared_paths(&idx_pairs);
        let dials_chrono_result = dials_chrono_router.greedy_shortest_shared_paths(&idx_pairs);
        let dials_path_ordered_result =
            dials_path_ordered_router.greedy_shortest_shared_paths(&idx_pairs);
        let dials_sorted_result = dials_sorted_router.greedy_shortest_shared_paths(&idx_pairs);
        let dijkstra_result = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs);
        let fastpaths_result = fastpaths_router.greedy_shortest_shared_paths(&idx_pairs);

        let dials_active_connected = ed.all_have_paths(&dials_active_result, &idx_pairs);
        let dials_chrono_connected = ed.all_have_paths(&dials_chrono_result, &idx_pairs);
        let dials_path_ordered_connected =
            ed.all_have_paths(&dials_path_ordered_result, &idx_pairs);
        let dials_sorted_connected = ed.all_have_paths(&dials_sorted_result, &idx_pairs);
        let djkstra_connected = ed.all_have_paths(&dijkstra_result, &idx_pairs);
        let fastpaths_connected = ed.all_have_paths(&fastpaths_result, &idx_pairs);

        let mut all_connected = true;

        macro_rules! check {
            ($cond:expr, $name:expr) => {{
                if !$cond {
                    println!("*** {name} not connected", name = $name);
                    all_connected = false;
                }
            }};
        }

        check!(dials_active_connected, "dials_hybrid_reduced_active");
        check!(dials_chrono_connected, "dials_hybrid_reduced_chrono");
        check!(dials_path_ordered_connected, "dials_hybrid_reduced");
        check!(dials_sorted_connected, "dials_sorted");
        check!(djkstra_connected, "dijkstra");
        check!(fastpaths_connected, "fastpaths");

        if !all_connected {
            any_failures = true;
            println!("*** Failure using pairs: {wp_pairs:?}");
        }

        fn sum_index_weights(ed: &ExplorationData, idxs: &[usize]) -> u32 {
            ed.index_to_weight_many(idxs).iter().sum()
        }

        rank_results
            .get_mut("dials_active")
            .unwrap()
            .push(sum_index_weights(&ed, &dials_active_result));
        rank_results
            .get_mut("dials_chrono")
            .unwrap()
            .push(sum_index_weights(&ed, &dials_chrono_result));
        rank_results
            .get_mut("dials_path_ordered")
            .unwrap()
            .push(sum_index_weights(&ed, &dials_path_ordered_result));
        rank_results
            .get_mut("dials_sorted")
            .unwrap()
            .push(sum_index_weights(&ed, &dials_sorted_result));
        rank_results
            .get_mut("dijkstra")
            .unwrap()
            .push(sum_index_weights(&ed, &dijkstra_result));
        rank_results
            .get_mut("fastpaths")
            .unwrap()
            .push(sum_index_weights(&ed, &fastpaths_result));
    }

    println!("=== {label} ===");
    for (name, costs) in rank_results {
        let sum: u32 = costs.iter().sum();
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
