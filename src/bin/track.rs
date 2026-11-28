use std::{path::PathBuf, time::Instant};

use anyhow::Result;
use clap::Parser;
use visual_tracking::tracking::{run, run_with_radial_distortion};

#[derive(Parser)]
#[command(
    about = "Reconstruct a trajectory and sparse point cloud from a rectified stereo recording"
)]
struct Args {
    /// Directory containing left.mp4, right.mp4, calibration.json and timestamps.csv.
    recording: PathBuf,
    /// Directory for the trajectory, pose status and point cloud.
    output: PathBuf,
    /// Fit one residual radial distortion coefficient per camera in bundle adjustment.
    #[arg(long)]
    refine_radial_distortion: bool,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let start = Instant::now();
    let result = if args.refine_radial_distortion {
        run_with_radial_distortion(&args.recording, &args.output)?
    } else {
        run(&args.recording, &args.output)?
    };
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
    if args.refine_radial_distortion {
        let [left, right] = result.radial_k1;
        println!("Bundle residual k1: left {left:+.6e}, right {right:+.6e}");
    }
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
