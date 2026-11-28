# Stereo trajectory tracking

Two Rust commands for the Rohde & Schwarz hackaTUM challenge. `track` estimates the left camera's motion and builds a sparse 3D point cloud. `score` compares a pair of trajectories.

## Build and run

Install stable Rust, FFmpeg, OpenCV 4 and Clang. Use Homebrew on macOS.

```sh
brew install ffmpeg opencv@4 llvm pkgconf
export PKG_CONFIG_PATH="$(brew --prefix opencv@4)/lib/pkgconfig"
export LIBCLANG_PATH="$(brew --prefix llvm)/lib"
```

Install the native dependencies with apt on Ubuntu.

```sh
sudo apt-get install ffmpeg libopencv-dev clang libclang-dev pkg-config
```

Build and run on an extracted recording directory with `left.mp4`, `right.mp4`, `timestamps.csv`, `calibration.json` and, when available, `imu.csv`.

```sh
cargo build --release --locked
target/release/track /path/to/dataset_extracted/seq01 data/results/seq01
target/release/score /path/to/dataset_extracted/seq01/trajectory.txt data/results/seq01/trajectory.txt
```

- `trajectory.txt` has one row per camera timestamp, in the original order. Each row is `timestamp_ms tx ty tz qx qy qz qw`. Translation is in meters and the pose maps from the left camera into the first tracked camera's frame. The command reports how many poses it had to interpolate or hold.
- `pointcloud.ply` contains the sparse stereo landmarks in the same coordinate frame, with grayscale vertex colors.
- `--backend auto` uses Metal for batch stereo patch matching when available and uses CPU otherwise. Pass `--backend cpu` or `--backend metal` to select a backend explicitly.

## Score two files

```sh
cargo run --release --locked --no-default-features --bin score -- reference.csv estimate.csv
```

CSV and whitespace-delimited challenge files use the same eight columns. A header is optional. The scorer matches each reference timestamp within 1 ms and fills gaps using the last matched pose, using the first match for leading gaps. It rigidly aligns positions and independently aligns orientations before reporting the mean errors and timestamp coverage. The standalone scorer only needs Rust.

## How tracking works

1. `dataset.rs` streams grayscale stereo pairs from FFmpeg and reads the calibration.
2. `stereo.rs` searches for each corner along its epipolar row. `vision.rs` refines matches with Lucas–Kanade, follows them across frames, and estimates each pose with PnP.
3. `keyframes.rs` links revisits using SIFT and subpixel patch checks. `bundle.rs` jointly refines the poses, landmarks and small corrections to the camera intrinsics using the stereo observations and calibrated gyro measurements.
4. The tracker fills any remaining pose gaps and writes the trajectory and point cloud.

Run `cargo test --release --locked` for the scoring tests and a tracker smoke test that generates a small stereo recording. GitHub Actions runs the checks on Linux and macOS.

The benchmark report records runtime for all 20 trajectories and scoring errors for the ten labeled recordings. [Recording benchmarks](docs/benchmarks.md)
