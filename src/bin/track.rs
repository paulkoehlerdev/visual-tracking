use std::{path::PathBuf, time::Instant};

use anyhow::Result;
use clap::Parser;
use visual_tracking::tracking::run;

#[derive(Parser)]
#[command(
    about = "Reconstruct a trajectory and sparse point cloud from a rectified stereo recording"
)]
struct Args {
    /// Directory containing left.mp4, right.mp4, calibration.json and timestamps.csv.
    recording: PathBuf,
    /// Directory for the trajectory, pose status and point cloud.
    output: PathBuf,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let start = Instant::now();
    let result = run(&args.recording, &args.output)?;
    println!(
        "{} poses ({} gap-filled), {} points from {} image pairs, {:.2} s [RootSIFT {}; {:.2} s matching, {:.2} s registration, {:.2} s bundle]",
        result.frames,
        result.interpolated,
        result.points,
        result.image_pairs,
        start.elapsed().as_secs_f64(),
        result.matching_backend,
        result.matching_s,
        result.registration_s,
        result.bundle_s,
    );
    println!(
        "Bundle disparity correction {:+.4} px",
        result.disparity_offset_px
    );
    let stereo = if result.stereo_capture_timestamps {
        "capture timestamps"
    } else {
        "video PTS (capture timestamps unavailable)"
    };
    println!("Stereo timing: {stereo}");
    if let Some(offset) = result.gyro_offset_ms {
        println!(
            "Gyro timing: camera timestamp {offset:+.2} ms, {} constraints",
            result.gyro_constraints
        );
    } else {
        println!("Gyro timing: no calibrated offset, 0 constraints");
    }
    Ok(())
}
