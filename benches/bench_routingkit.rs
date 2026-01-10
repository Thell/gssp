fn main() {
    divan::main();
}

use exploration_cch::{common::ExplorationData, routing_kit::RoutingKitRouter};
use routingkit_cch::{CCHMetric, CCHQuery};

const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 11] = [5, 10, 50, 75, 100, 125, 150, 175, 200, 250, 300];

#[divan::bench(name = "query_100_random_pairs", sample_count = 2_000)]
fn bench_query(bencher: divan::Bencher) {
    let ed = ExplorationData::load_from_json(None);

    let router = RoutingKitRouter::new(None);
    let metric = CCHMetric::new(&router.cch, router.weights.clone());

    // Keep min_path length short to ensure we have enough pairs
    let pairs = router
        .exploration_data
        .generate_wp_pairs_seeded(100, false, Some(5));
    let idx_pairs: Vec<(u32, u32)> = pairs
        .iter()
        .map(|&(from, to)| {
            (
                ed.waypoint_to_index[&from] as u32,
                ed.waypoint_to_index[&to] as u32,
            )
        })
        .collect();

    bencher.bench_local(|| {
        let mut q = CCHQuery::new(&metric);
        for &(s, t) in &idx_pairs {
            q.add_source(s, 0);
            q.add_target(t, 0);
            let res = q.run();
            divan::black_box(res.node_path());
        }
    });
}

#[divan::bench(
    args = TEST_ARGS_FOR_PAIR_COUNTS,
    name = "greedy_shared_shortest_paths"
)]
fn bench_greedy_shared_paths(bencher: divan::Bencher, pair_count: usize) {
    let mut router = RoutingKitRouter::new(None);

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
        let mut idx_pairs_clone = idx_pairs.clone();
        divan::black_box(router.greedy_shortest_shared_paths(&mut idx_pairs_clone));
    });
}
