fn main() {
    divan::main();
}

use exploration_cch::{common::ExplorationData, dials_bidir_directed::DialsBiDirDirectedRouter};

const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 11] = [5, 10, 50, 75, 100, 125, 150, 175, 200, 250, 300];

#[divan::bench(name = "query_100_random_pairs", sample_count = 1_000)]
fn bench_query(bencher: divan::Bencher) {
    let ed = ExplorationData::load_from_json(None);
    let mut router = DialsBiDirDirectedRouter::new(None);

    let weights = router.weights.iter().map(|&w| w as u8).collect::<Vec<_>>();

    // Keep min_path length short to ensure we have enough pairs
    // In order to keep the benchmarks comparative to the others don't include super root
    let pairs = ed.generate_wp_pairs_seeded(100, false, Some(5));
    let idx_pairs: Vec<(usize, usize)> = pairs
        .iter()
        .map(|&(from, to)| (ed.waypoint_to_index[&from], ed.waypoint_to_index[&to]))
        .collect();

    let cutoff = ed.num_nodes as u32;

    bencher.bench_local(|| {
        for &(s, t) in &idx_pairs {
            if let Some((_, meet)) = router.dials_path_bidir_directed(&weights, s, t, cutoff) {
                divan::black_box(router.rebuild_path_bidir(s, t, meet));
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
    let mut router = DialsBiDirDirectedRouter::new(None);

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_wp_pairs_seeded(pair_count, true, Some(5));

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
