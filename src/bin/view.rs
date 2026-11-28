use std::path::PathBuf;

use anyhow::Result;
use clap::Parser;

#[derive(Parser)]
#[command(about = "Explore a stereo trajectory and its 3D landmarks")]
struct Args {
    /// Directory containing the tracker outputs.
    output: PathBuf,
    /// Recording directory containing the stereo calibration.
    recording: PathBuf,
}

fn main() -> Result<()> {
    let args = Args::parse();
    visual_tracking::view::run(&args.output, &args.recording)
}
