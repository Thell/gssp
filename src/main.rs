use clap::Parser;
use parking_lot::RwLock;
use rust_loguru::handler::console::ConsoleHandler;
use rust_loguru::{LogLevel, Logger, debug, info, init};
use std::sync::Arc;

use exploration_cch::fast_path::FastPathsRouter;

#[derive(Parser, Debug)]
#[command(author, version, about)]
struct Args {
    #[arg(short, long)]
    from: usize,

    #[arg(short, long)]
    to: usize,

    #[arg(short, long)]
    verbose: bool,
}

fn main() {
    let args = Args::parse();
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
    let mut router = FastPathsRouter::new(None);

    info!("Querying {} → {}", args.from, args.to);

    match router.query_wp(args.from, args.to) {
        None => {
            println!("No path found from {} to {}", args.from, args.to);
        }
        Some(path) => {
            println!("Path: {:?}", path);

            let true_cost: usize = path
                .iter()
                .map(|wp| {
                    let idx = router.exploration_data.waypoint_to_index[wp];
                    router.exploration_data.index_to_weight[&idx]
                })
                .sum();

            println!("Waypoint cost: {}", true_cost);

            if args.verbose {
                debug!("Detailed path info:");

                let mut fast_cost = 0usize;
                for wp in &path {
                    let idx = router.exploration_data.waypoint_to_index[wp];
                    let cost = router.exploration_data.index_to_weight[&idx];
                    debug!("  wp {} → cost {}", wp, cost);
                    fast_cost += cost + 1;
                }

                debug!("Fast-Paths (shifted) cost: {}", fast_cost);
            }
        }
    }
}
