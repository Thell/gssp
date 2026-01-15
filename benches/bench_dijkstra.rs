fn main() {
    divan::main();
}

use petgraph::graph::NodeIndex;

use exploration_cch::dijkstra::DijkstraRouter;

const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 11] = [5, 10, 50, 75, 100, 125, 150, 175, 200, 250, 300];

#[divan::bench(name = "query_100_random_pairs", sample_count = 100)]
fn bench_query(bencher: divan::Bencher) {
    let mut router = DijkstraRouter::new(None);

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_idx_pairs_seeded(100, false, Some(5))
        .iter()
        .map(|&(from, to)| (NodeIndex::new(from), NodeIndex::new(to)))
        .collect::<Vec<_>>();

    bencher.bench_local(|| {
        for &(from, to) in &pairs {
            let res = router.bidirectional_dials(&router.graph.clone(), from, to, None);
            divan::black_box(res);
        }
    });
}

#[divan::bench(
    args = TEST_ARGS_FOR_PAIR_COUNTS,
    name = "greedy_shared_shortest_paths",
    sample_count = 100
)]
fn bench_greedy_shared_paths(bencher: divan::Bencher, pair_count: usize) {
    let mut router = DijkstraRouter::new(None);

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_idx_pairs_seeded(pair_count, false, Some(5));

    bencher.bench_local(|| {
        divan::black_box(router.greedy_shortest_shared_paths(&pairs));
    });
}
