fn main() {
    divan::main();
}

use exploration_cch::dials_hybrid_reduced_dst_chrono::DialsBiDirHybridRouter;
use exploration_cch::new_common::ExplorationData;

const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 11] = [5, 10, 50, 75, 100, 125, 150, 175, 200, 250, 300];

#[divan::bench(name = "query_100_random_pairs", sample_count = 1_000)]
fn bench_query(bencher: divan::Bencher) {
    let ed = ExplorationData::load_from_json(None);
    let mut router = DialsBiDirHybridRouter::new(None);

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_wp_pairs_seeded(100, false, Some(5));
    let idx_pairs: Vec<(usize, usize)> = pairs
        .iter()
        .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
        .collect();

    bencher.bench_local(|| {
        for &(s, t) in &idx_pairs {
            if let Some((_, meet)) = router.dials_path_bidir(
                &ed.index_to_in_neighbors,
                &ed.index_to_weight,
                &ed.index_to_out_neighbors_weighted,
                s,
                t,
                u32::MAX,
            ) {
                let path_indices = router.rebuild_path_bidir(s, t, meet);
                divan::black_box(path_indices);
            }
        }
    });
}

#[divan::bench(
    args = TEST_ARGS_FOR_PAIR_COUNTS,
    name = "greedy_shared_shortest_paths",
    sample_count = 1_000
)]
fn bench_greedy_shared_paths(bencher: divan::Bencher, pair_count: usize) {
    let mut router = DialsBiDirHybridRouter::new(None);

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_wp_pairs_seeded(pair_count, false, Some(5));

    let idx_pairs: Vec<(usize, usize)> = pairs
        .iter()
        .map(|&(from, to)| {
            (
                router.exploration_data.waypoint_to_index[&from],
                router.exploration_data.waypoint_to_index[&to],
            )
        })
        .collect();

    // let call_count = idx_pairs.len();
    // bencher.counter(call_count).bench_local(|| {
    bencher.bench_local(|| {
        divan::black_box(router.greedy_shortest_shared_paths(&idx_pairs));
    });
}
