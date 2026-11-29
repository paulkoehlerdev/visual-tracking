use std::path::PathBuf;

use anyhow::Result;
use clap::Parser;
use visual_tracking::score::{compare, read};

#[derive(Parser)]
#[command(about = "Score a single trajectory against its reference")]
struct Args {
    /// Reference trajectory (CSV or challenge TXT).
    reference: PathBuf,
    /// Estimated trajectory (CSV or challenge TXT).
    estimate: PathBuf,
    /// Show this many frames with the largest aligned position errors.
    #[arg(long, default_value_t = 0)]
    worst_frames: usize,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let mut comparison = compare(&read(&args.reference)?, &read(&args.estimate)?)?;
    let errors = comparison.errors;
    println!(
        "Matched frames: {}/{}",
        errors.matched_frames, errors.reference_frames
    );
    println!("Mean position error: {:.9} m", errors.mean_position_m);
    println!("Max position error: {:.9} m", errors.max_position_m);
    println!(
        "Mean orientation error: {:.9} deg",
        errors.mean_orientation_deg
    );
    println!("Position RMSE: {:.9} m", errors.rmse_position_m);
    println!("Orientation RMSE: {:.9} deg", errors.rmse_orientation_deg);
    if let Some(scale) = errors.position_scale_factor {
        println!("Position scale factor (estimate to reference): {scale:.9}");
    } else {
        println!("Position scale factor (estimate to reference): unavailable");
    }
    if args.worst_frames > 0 {
        // The stable sort keeps timestamp order for ties.
        comparison
            .frames
            .sort_by(|a, b| b.position_m.total_cmp(&a.position_m));
        println!("timestamp_ms,position_error_mm,orientation_error_deg");
        for frame in comparison.frames.iter().take(args.worst_frames) {
            println!(
                "{},{:.6},{:.6}",
                frame.timestamp_ms,
                frame.position_m * 1000.0,
                frame.orientation_deg
            );
        }
    }
    Ok(())
}
