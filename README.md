# Stereo trajectory tracking

Rust tools for the Rohde & Schwarz hackaTUM challenge. `track` estimates the left camera's motion and builds a sparse 3D point cloud. `view` opens an interactive 3D reconstruction. `score` compares a pair of trajectories.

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

Build Rust and run on an extracted recording directory with `left.mp4`, `right.mp4`, `timestamps.csv`, `calibration.json` and, when available, `imu.csv`. Keep `ffmpeg` and `ffprobe` on `PATH`.

```sh
cargo build --release --locked
recording=/path/to/dataset_extracted/seq01
target/release/track "$recording" data/results/seq01
target/release/score "$recording/trajectory.txt" data/results/seq01/trajectory.txt
```

- `trajectory.txt` has one row per camera timestamp, in the original order. Each row is `timestamp_ms tx ty tz qx qy qz qw`. Translation is in meters and the pose maps from the left camera into the first tracked camera's frame. The command reports how many poses it had to interpolate or hold.
- `pose_status.csv` gives the source of each pose. `tracked` means the frame had visual support. `interpolated` fills a gap between tracked frames, and `held` reuses the nearest tracked pose at a recording boundary. The `_gyro` suffix means the fill uses gyro rotation.
- `pointcloud.ply` contains the sparse stereo landmarks in the same coordinate frame, with grayscale vertex colors.
- `observations.csv` links measured pixels to the zero-based frame and vertex indices. Coordinates are blank for a camera that did not observe that landmark.
- RootSIFT matching runs on the CPU using OpenCV.
- The tracker reports the fitted disparity correction in pixels. Add this value to the disparity computed with the supplied intrinsics. The fit keeps the metric baseline fixed and uses only the recording's measurements.

### Sensor timestamps

For new recordings, use the header `timestamp_ms,right_timestamp_ms` in `timestamps.csv`. Write left and right capture times in milliseconds from a common clock, one row per stereo pair in video presentation order. The tracker checks both timelines and rejects pairs more than 1 ms apart. The left timestamp is used for the trajectory. The original single-column format also works. In that format the tracker checks the MP4 presentation timestamps against each other. Identical presentation timestamps can conceal shifted image content if a recording tool regenerated them.

After camera registration, the tracker estimates a constant offset from visual rotations within a ±60 ms search range. It reports the offset as the value added to a camera timestamp to query the IMU. Once it finds an identifiable offset, the same alignment and rate-bias correction apply to bundle adjustment and pose filling. IMU timestamps must be strictly increasing. Gyro constraints stop at a sample gap longer than 2.5 times the median IMU interval.

## View a reconstruction

```sh
cargo run --release --locked --no-default-features --features viewer --bin view -- \
    data/results/seq01 /path/to/dataset_extracted/seq01
```

Pass the tracker output directory and the corresponding recording directory. The viewer uses the recording's `calibration.json` to draw the selected frame's left and right camera frustums along the estimated trajectory. The camera pair is synchronized with both recorded camera feeds. Use the **Video** button to show or hide the feeds. The 3D view runs without OpenCV. Video playback uses FFmpeg on `PATH`.

Drag to orbit, right-drag to pan, and scroll to zoom. Use **Fit rig** (**F**) to zoom in on the path and cameras, or **Fit scene** (**R**) for the full view. Drag the timeline to scrub, use the arrow keys to step by one frame, and press **Space** to play or pause.

Yellow marks connect the selected frame's measured pixels to their landmarks in the 3D cloud. The viewer can also open older results and show their SIFT subset when available.

## Score two files

```sh
cargo run --release --locked --no-default-features --bin score -- reference.csv estimate.csv
```

CSV and whitespace-delimited challenge files use the same eight columns. A header is optional. The scorer matches each reference timestamp within 1 ms and fills gaps using the last matched pose, using the first match for leading gaps. It rigidly aligns positions and independently aligns orientations before reporting mean errors, position and orientation RMSE, and timestamp coverage. The standalone scorer only needs Rust.

The position scale factor is fitted on unique timestamp matches. A factor below 1 means the estimate is too large, and a factor above 1 means it is too small.

## How tracking works

1. FFmpeg decodes both videos to grayscale. The tracker schedules same-time stereo pairs, all four camera combinations up to 15 frames apart, and all four combinations between keyframes sampled every tenth timestamp across the recording.
2. RootSIFT extracts descriptors and builds a search index once per image. The matcher reuses those indexes across pairs and keeps reciprocal matches that pass a nearest-neighbor ratio test. Stereo calibration and OpenCV verify the matches, then observations of the same image point form tracks.
3. The tracker triangulates an initial metric map from stereo. It registers each rig pose using OpenCV PnP with 3D landmarks seen by either camera. It adds landmarks as more cameras register.
4. Global bundle adjustment jointly refines rig poses, landmarks, intrinsics, and the right camera's principal-point offset. It uses Huber loss per image measurement, weights RootSIFT observations by keypoint size, and refits after successive chi-square outlier checks. Calibrated gyro rotations can constrain the solve. The tracker fills remaining pose gaps and exports the reconstruction.

Run `cargo test --release --locked` for scoring and tracking tests, including synthetic stereo and gyro timing regressions. GitHub Actions runs the checks on Linux and macOS.

The benchmark report includes historical results for the previous tracking pipeline. [Recording benchmarks](docs/benchmarks.md)
