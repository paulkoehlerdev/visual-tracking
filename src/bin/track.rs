use std::{path::PathBuf, time::Instant};

use anyhow::Result;
use clap::Parser;
use visual_tracking::tracking::{Backend, run};

#[derive(Parser)]
#[command(about = "Recover a trajectory and sparse point cloud from a rectified stereo recording")]
struct Args {
    /// Directory containing left.mp4, right.mp4, calibration.json and timestamps.csv.
    recording: PathBuf,
    /// Directory for trajectory.txt and pointcloud.ply.
    output: PathBuf,
    #[arg(long, value_enum, default_value_t = Backend::Auto)]
    backend: Backend,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let start = Instant::now();
    let result = run(&args.recording, &args.output, args.backend)?;
    println!(
        "{} poses ({} interpolated), {} points, {:.2} s [{}; {:.2} s tracking, {:.2} s bundle]",
        result.frames,
        result.interpolated,
        result.points,
        start.elapsed().as_secs_f64(),
        result.backend,
        result.tracking_s,
        result.bundle_s,
    );
    Ok(())
}
