fn main() {
    divan::main();
}

use exploration_cch::fast_path::FastPathsRouter;

const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 11] = [5, 10, 50, 75, 100, 125, 150, 175, 200, 250, 300];

#[divan::bench(name = "query_100_random_pairs", sample_count = 1_000)]
fn bench_query(bencher: divan::Bencher) {
    let mut router = FastPathsRouter::new(None);

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_idx_pairs_seeded(100, false, Some(5));

    bencher.bench_local(|| {
        for &(s, t) in &pairs {
            let result = router.calc.calc_path(&router.fast_graph, s, t).unwrap();
            let path = result.get_nodes();
            divan::black_box(path);
        }
    });
}

#[divan::bench(
    args = TEST_ARGS_FOR_PAIR_COUNTS,
    name = "greedy_shared_shortest_paths"
)]
fn bench_greedy_shared_paths(bencher: divan::Bencher, pair_count: usize) {
    let mut router = FastPathsRouter::new(None);

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_idx_pairs_seeded(pair_count, false, Some(5));

    bencher.bench_local(|| {
        divan::black_box(router.greedy_shortest_shared_paths(&pairs));
    });
}
