// test_approximation_costs.rs

use std::collections::HashMap;

use exploration_cch::dials_dst_active::DialsRouter as DialsActiveRouter;
use exploration_cch::dials_dst_chrono::DialsRouter as DialsChronoRouter;
use exploration_cch::dials_path_ordered::DialsRouter as DialsPathOrderedRouter;
use exploration_cch::dials_sorted::DialsRouter as DialsSortedRouter;
use exploration_cch::dijkstra::DijkstraRouter;
use exploration_cch::fast_path::FastPathsRouter;

use exploration_cch::common::ExplorationData;

// NOTE: Keep this around for historical comparison
const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 8] = [5, 10, 50, 75, 100, 125, 150, 175];

#[test]
/// NOTE: It is expected that the routers produce different results because they are approximations
/// and each searches the search space in a different order so when the zero-weight augmentation
/// is applied the results can differ.
/// As such this is more of an analysis tool than a test
fn test_approximation_costs_seeded() {
    let mut new_ed = ExplorationData::load_from_json(None);

    let mut dials_active_router = DialsActiveRouter::new(None);
    let mut dials_chrono_router = DialsChronoRouter::new(None);
    let mut dials_path_ordered_router = DialsPathOrderedRouter::new(None);
    let mut dials_sorted_router = DialsSortedRouter::new(None);
    let mut dijkstra_router = DijkstraRouter::new(None);
    let mut fastpaths_router = FastPathsRouter::new(None);

    let mut rank_results: HashMap<String, Vec<u32>> = HashMap::with_capacity(5);

    let mut any_failures = false;
    for pair_count in TEST_ARGS_FOR_PAIR_COUNTS {
        println!("*** pair count: {pair_count}");
        let allow_super_root = false;
        let min_distance = Some(3);
        let pairs = new_ed.generate_wp_pairs_seeded(pair_count, allow_super_root, min_distance);
        let idx_pairs_vec: Vec<(usize, usize)> = pairs
            .iter()
            .map(|&(from, to)| {
                (
                    new_ed.waypoint_to_index[&from],
                    new_ed.waypoint_to_index[&to],
                )
            })
            .collect();

        let dials_active_result = dials_active_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_chrono_result = dials_chrono_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_path_ordered_result =
            dials_path_ordered_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dials_sorted_result = dials_sorted_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let dijkstra_result = dijkstra_router.greedy_shortest_shared_paths(&idx_pairs_vec);
        let fastpaths_result = fastpaths_router.greedy_shortest_shared_paths(&idx_pairs_vec);

        let dials_active_is_connected = new_ed.all_have_paths(&dials_active_result, &idx_pairs_vec);
        let dials_chrono_is_connected = new_ed.all_have_paths(&dials_chrono_result, &idx_pairs_vec);
        let dials_path_ordered_is_connected =
            new_ed.all_have_paths(&dials_path_ordered_result, &idx_pairs_vec);
        let dials_sorted_is_connected = new_ed.all_have_paths(&dials_sorted_result, &idx_pairs_vec);
        let dijkstra_is_connected = new_ed.all_have_paths(&dijkstra_result, &idx_pairs_vec);
        let fastpaths_is_connected = new_ed.all_have_paths(&fastpaths_result, &idx_pairs_vec);

        let all_connected = true
            && dials_active_is_connected
            && dials_chrono_is_connected
            && dials_path_ordered_is_connected
            && dials_sorted_is_connected
            && dijkstra_is_connected
            && fastpaths_is_connected
            && true;
        if !all_connected {
            any_failures = true;
            println!("*** Failure using pairs: {pairs:?}");
        }

        if !dials_active_is_connected {
            println!("*** dials_active not connected");
        }
        if !dials_chrono_is_connected {
            println!("*** dials_chrono not connected");
        }
        if !dials_path_ordered_is_connected {
            println!("*** dials_path_ordered not connected");
        }
        if !dials_sorted_is_connected {
            println!("*** dials_sorted not connected");
        }
        if !dijkstra_is_connected {
            println!("*** dijkstra not connected");
        }
        if !fastpaths_is_connected {
            println!("*** fp not connected");
        }

        let dials_active_cost = new_ed
            .index_to_weight_many(&dials_active_result)
            .iter()
            .sum::<u32>();
        let dials_chrono_cost = new_ed
            .index_to_weight_many(&dials_chrono_result)
            .iter()
            .sum::<u32>();
        let dials_path_ordered_cost = new_ed
            .index_to_weight_many(&dials_path_ordered_result)
            .iter()
            .sum::<u32>();
        let dials_sorted_cost = new_ed
            .index_to_weight_many(&dials_sorted_result)
            .iter()
            .sum::<u32>();
        let dijkstra_cost = new_ed
            .index_to_weight_many(&dijkstra_result)
            .iter()
            .sum::<u32>();
        let fp_cost = new_ed
            .index_to_weight_many(&fastpaths_result)
            .iter()
            .sum::<u32>();

        rank_results
            .entry("dials_active".to_string())
            .and_modify(|v| v.push(dials_active_cost))
            .or_insert(vec![dials_active_cost]);
        rank_results
            .entry("dials_chrono".to_string())
            .and_modify(|v| v.push(dials_chrono_cost))
            .or_insert(vec![dials_chrono_cost]);
        rank_results
            .entry("dials_path_ordered".to_string())
            .and_modify(|v| v.push(dials_path_ordered_cost))
            .or_insert(vec![dials_path_ordered_cost]);
        rank_results
            .entry("dials_sorted".to_string())
            .and_modify(|v| v.push(dials_sorted_cost))
            .or_insert(vec![dials_sorted_cost]);
        rank_results
            .entry("dijkstra".to_string())
            .and_modify(|v| v.push(dijkstra_cost))
            .or_insert(vec![dijkstra_cost]);
        rank_results
            .entry("fast_paths".to_string())
            .and_modify(|v| v.push(fp_cost))
            .or_insert(vec![fp_cost]);
    }

    println!("rank_results:");
    for result in rank_results {
        let result_sum = result.1.iter().sum::<u32>();
        println!("{}: {:?} ({})", result.0, result.1, result_sum);
    }

    assert!(!any_failures);
}
