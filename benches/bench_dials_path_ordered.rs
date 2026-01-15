fn main() {
    divan::main();
}

use exploration_cch::dials_path_ordered::DialsRouter;

const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 11] = [5, 10, 50, 75, 100, 125, 150, 175, 200, 250, 300];

#[divan::bench(name = "query_100_random_pairs", sample_count = 5_000)]
fn bench_query(bencher: divan::Bencher) {
    let mut router = DialsRouter::new(None);

    let index_to_in_neighbors = router.exploration_data.index_to_in_neighbors.clone();
    let index_to_weight = router.exploration_data.index_to_weight.clone();
    let index_to_out_neighbors_weighted = router
        .exploration_data
        .index_to_out_neighbors_weighted
        .clone();

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_idx_pairs_seeded(100, false, Some(5));

    bencher.bench_local(|| {
        for &(s, t) in pairs.iter() {
            if let Some((_, meet)) = router.dials_path_bidir(
                &index_to_in_neighbors,
                &index_to_weight,
                &index_to_out_neighbors_weighted,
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
    sample_count = 5_000
)]
fn bench_greedy_shared_paths(bencher: divan::Bencher, pair_count: usize) {
    let mut router = DialsRouter::new(None);

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_idx_pairs_seeded(pair_count, false, Some(5));

    bencher.bench_local(|| {
        divan::black_box(router.greedy_shortest_shared_paths(&pairs));
    });
}
