use clap::Parser;
use parking_lot::RwLock;
use rust_loguru::handler::console::ConsoleHandler;
use rust_loguru::{LogLevel, Logger, info, init};
use std::sync::Arc;

use exploration_cch::dials_bidir_directed_dst::DialsBiDirDirectedDSTRouter;

#[derive(Parser, Debug)]
#[command(author, version, about)]
struct Args {
    /// Number of random (s, t) pairs to generate
    #[arg(short = 'p', long)]
    pairs: Option<usize>,

    /// Number of iterations to run
    #[arg(short = 'i', long)]
    iters: Option<usize>,

    /// Enable verbose logging
    #[arg(short, long)]
    verbose: bool,
}

fn main() {
    let args = Args::parse();

    // Defaults when VS profiler passes no args
    let pair_count = args.pairs.unwrap_or(150);
    let iter_count = args.iters.unwrap_or(1000);

    // Logging setup
    let handler = Arc::new(RwLock::new(
        ConsoleHandler::stderr(LogLevel::Debug).with_colors(true),
    ));

    let level = if args.verbose {
        LogLevel::Debug
    } else {
        LogLevel::Info
    };

    let mut logger = Logger::new(level);
    logger.add_handler(handler);
    init(logger);

    info!("Loading exploration graph…");
    let mut router = DialsBiDirDirectedDSTRouter::new(None);

    info!("Generating {} pairs (min_path_len <= 5)…", pair_count);
    let pairs = router
        .exploration_data
        .generate_pairs(pair_count, true, Some(5));

    let idx_pairs: Vec<(usize, usize)> = pairs
        .iter()
        .map(|&(from, to)| {
            (
                router.exploration_data.waypoint_to_index[&from],
                router.exploration_data.waypoint_to_index[&to],
            )
        })
        .collect();

    info!(
        "Running greedy_shortest_shared_paths for {} iterations over {} pairs",
        iter_count,
        idx_pairs.len()
    );

    for _iter in 0..iter_count {
        let _ = router.greedy_shortest_shared_paths(&idx_pairs);
    }

    info!("Done.");
}
