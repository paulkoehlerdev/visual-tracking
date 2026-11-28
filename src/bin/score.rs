use std::path::PathBuf;

use anyhow::Result;
use clap::Parser;
use visual_tracking::score::{evaluate, read};

#[derive(Parser)]
#[command(about = "Score a single trajectory against its reference")]
struct Args {
    /// Reference trajectory (CSV or challenge TXT).
    reference: PathBuf,
    /// Estimated trajectory (CSV or challenge TXT).
    estimate: PathBuf,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let errors = evaluate(&read(&args.reference)?, &read(&args.estimate)?)?;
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
    Ok(())
}
