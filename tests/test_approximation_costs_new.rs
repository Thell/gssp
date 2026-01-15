// test_approximation_costs.rs

use std::collections::HashMap;

use exploration_cch::common::ExplorationData;

use exploration_cch::dials_dst_active::DialsRouter as DialsActiveRouter;
use exploration_cch::dials_dst_chrono::DialsRouter as DialsChronoRouter;
use exploration_cch::dials_path_ordered::DialsRouter as DialsPathOrderedRouter;
use exploration_cch::dials_sorted::DialsRouter as DialsSortedRouter;
use exploration_cch::dijkstra::DijkstraRouter;
use exploration_cch::fast_path::FastPathsRouter;

// NOTE: Keep this around for historical comparison
const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 8] = [5, 10, 50, 75, 100, 125, 150, 175];

struct RouterVariant {
    name: &'static str,
    create: fn() -> Box<dyn GreedyShortestSharedPaths>,
}

trait GreedyShortestSharedPaths {
    fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize>;
}

impl GreedyShortestSharedPaths for DialsActiveRouter {
    fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        self.greedy_shortest_shared_paths(pairs)
    }
}

impl GreedyShortestSharedPaths for DialsChronoRouter {
    fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        self.greedy_shortest_shared_paths(pairs)
    }
}
impl GreedyShortestSharedPaths for DialsPathOrderedRouter {
    fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        self.greedy_shortest_shared_paths(pairs)
    }
}
impl GreedyShortestSharedPaths for DialsSortedRouter {
    fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        self.greedy_shortest_shared_paths(pairs)
    }
}
impl GreedyShortestSharedPaths for DijkstraRouter {
    fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        self.greedy_shortest_shared_paths(pairs)
    }
}
impl GreedyShortestSharedPaths for FastPathsRouter {
    fn greedy_shortest_shared_paths(&mut self, pairs: &[(usize, usize)]) -> Vec<usize> {
        self.greedy_shortest_shared_paths(pairs)
    }
}

const ROUTER_VARIANTS: &[RouterVariant] = &[
    RouterVariant {
        name: "dials_active",
        create: || Box::new(DialsActiveRouter::new(None)),
    },
    RouterVariant {
        name: "dials_chrono",
        create: || Box::new(DialsChronoRouter::new(None)),
    },
    RouterVariant {
        name: "dials_path_ordered",
        create: || Box::new(DialsPathOrderedRouter::new(None)),
    },
    RouterVariant {
        name: "dials_sorted",
        create: || Box::new(DialsSortedRouter::new(None)),
    },
    RouterVariant {
        name: "dijkstra",
        create: || Box::new(DijkstraRouter::new(None)),
    },
    RouterVariant {
        name: "fastpaths",
        create: || Box::new(FastPathsRouter::new(None)),
    },
];

// MARK: - Test Runner

fn run_test(label: &str, seeded: bool, use_super_root: bool) {
    let mut ed = ExplorationData::load_from_json(None);

    // Create one instance per variant
    let mut routers: Vec<(String, Box<dyn GreedyShortestSharedPaths>)> = ROUTER_VARIANTS
        .iter()
        .map(|v| (v.name.to_string(), (v.create)()))
        .collect();

    let mut rank_results: HashMap<String, Vec<u32>> = HashMap::new();
    for (name, _) in &routers {
        rank_results.insert(name.clone(), Vec::new());
    }

    let mut any_failures = false;

    // for pair_count in (5..=300).step_by(5) {
    for &pair_count in TEST_ARGS_FOR_PAIR_COUNTS.iter() {
        println!("*** pair count: {pair_count}");

        let pairs = if seeded {
            ed.generate_idx_pairs_seeded(pair_count, use_super_root, Some(5))
        } else {
            ed.generate_idx_pairs_random(pair_count, use_super_root, Some(5))
        };

        // Compute results for all routers
        let mut results: Vec<Vec<usize>> = Vec::new();
        for (_, router) in &mut routers {
            let result = router.greedy_shortest_shared_paths(&pairs);
            results.push(result);
        }

        // Check connectivity
        let mut all_connected = true;

        for (i, (name, _)) in routers.iter().enumerate() {
            let connected = ed.all_have_paths(&results[i], &pairs);
            if !connected {
                println!("*** {name} not connected");
                all_connected = false;
            }
        }

        if !all_connected {
            any_failures = true;
            let wp_pairs: Vec<_> = pairs
                .iter()
                .map(|(s, t)| (ed.index_to_waypoint[*s], ed.index_to_waypoint[*t]))
                .collect();
            println!("*** Failure using pairs: {wp_pairs:?}");
        }

        // Collect costs
        fn sum_index_weights(ed: &ExplorationData, idxs: &[usize]) -> u32 {
            ed.index_to_weight_many(idxs).iter().sum()
        }

        for (i, (name, _)) in routers.iter().enumerate() {
            let cost = sum_index_weights(&ed, &results[i]);
            rank_results.get_mut(name).unwrap().push(cost);
        }
    }

    println!("=== {label} ===");
    for (name, costs) in &rank_results {
        let total: u32 = costs.iter().sum();
        println!("{name}: {costs:?} (total: {total})");
    }

    assert!(!any_failures, "Connectivity failure detected");
}

// MARK: - Tests

#[test]
fn test_approximation_costs_seeded() {
    run_test("seeded (normal)", true, false);
}

#[test]
fn test_approximation_costs_random() {
    run_test("random (normal)", false, false);
}

#[test]
fn test_approximation_costs_seeded_with_super_root() {
    run_test("seeded (super-root)", true, true);
}

#[test]
fn test_approximation_costs_random_with_super_root() {
    run_test("random (super-root)", false, true);
}
