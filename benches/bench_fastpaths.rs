fn main() {
    divan::main();
}

use nohash_hasher::IntMap;
use rand::{Rng, SeedableRng, rngs::StdRng};

use exploration_cch::common::{ExplorationData, ExplorationNodeData};
use exploration_cch::fast_path::FastPathsRouter;
use fast_paths::{FastGraph, InputGraph, prepare_with_order};

const TEST_ARGS_FOR_PAIR_COUNTS: [usize; 11] = [5, 10, 50, 75, 100, 125, 150, 175, 200, 250, 300];

fn build_inputgraph(
    nodes: &Vec<ExplorationNodeData>,
    index_of: &IntMap<usize, usize>,
) -> fast_paths::InputGraph {
    let mut input_graph = InputGraph::new();
    for node in nodes.iter() {
        let u = index_of[&node.waypoint_key];
        for &nbr_key in &node.link_list {
            if let Some(&v) = index_of.get(&nbr_key) {
                let mut w = nodes[v].need_exploration_point * 10_000;
                if w == 0 {
                    w = 1;
                }
                input_graph.add_edge(u, v, w);
            }
        }
    }

    input_graph
}

fn prepare_inputgraph(input_graph: &mut InputGraph) -> FastGraph {
    input_graph.freeze();
    fast_paths::prepare(&input_graph)
}

// --- Benchmarks ---
#[divan::bench(name = "build_prepare_fastgraph")]
fn bench_prepare(bencher: divan::Bencher) {
    let ed = ExplorationData::load_from_json(None);

    let input_graph = build_inputgraph(&ed.nodes, &ed.waypoint_to_index);
    bencher.bench_local(|| {
        let mut input_graph = input_graph.clone();
        divan::black_box(prepare_inputgraph(&mut input_graph));
    });
}

#[divan::bench(name = "build_prepare_fastgraph_with_order")]
fn bench_prepare_with_order(bencher: divan::Bencher) {
    let router = FastPathsRouter::new(None);

    let mut input_graph = router.input_graph.clone();
    let mut curr_edges = input_graph.get_edges().clone();
    input_graph.thaw();

    // Minimize weight of edge_count random edges
    let mut rng = StdRng::seed_from_u64(12345);
    for _ in 0..150 {
        let idx = rng.random_range(0..curr_edges.len());
        let edge = curr_edges[idx];
        input_graph.add_edge_bidir(edge.from, edge.to, 1);
        curr_edges.swap_remove(idx);
    }

    input_graph.freeze();

    // bencher.counter(edge_count).bench_local(|| {
    bencher.bench_local(|| {
        divan::black_box(
            prepare_with_order(&input_graph.clone(), &router.node_ordering)
                .expect("node ordering should prepare graph"),
        );
    });
}

#[divan::bench(name = "build_calculator")]
fn bench_build_calculator(bencher: divan::Bencher) {
    let router = FastPathsRouter::new(None);

    let mut input_graph = build_inputgraph(
        &router.exploration_data.nodes,
        &router.exploration_data.waypoint_to_index,
    );
    let fast_graph = prepare_inputgraph(&mut input_graph);
    bencher.bench_local(|| {
        divan::black_box(fast_paths::create_calculator(&fast_graph));
    });
}

#[divan::bench(name = "query_100_random_pairs", sample_count = 2_000)]
fn bench_query(bencher: divan::Bencher) {
    let ed = ExplorationData::load_from_json(None);

    let mut router = FastPathsRouter::new(None);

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
