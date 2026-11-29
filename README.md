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
- OpenCV extracts RootSIFT descriptors on the CPU. On Apple silicon, Metal searches for reciprocal descriptor matches. The CPU uses OpenCV's FLANN indexes when Metal is unavailable.
- The tracker reports the fitted disparity correction in pixels. Add this value to the disparity computed with the supplied intrinsics. The fit keeps the metric baseline fixed and uses only the recording's measurements.

The tracker uses one Rust pipeline and a fixed 550-feature budget per image for all recordings. RootSIFT provides stereo and temporal correspondences, which form tracks after geometric verification. Bundle adjustment jointly refines camera poses, landmarks, and the stereo calibration correction using Huber loss. Tracking uses the videos, calibration, timestamps, and optional IMU measurements. The benchmark scorer reads the reference trajectory afterward.

### Sensor timestamps

For new recordings, use the header `timestamp_ms,right_timestamp_ms` in `timestamps.csv`. Write left and right capture times in milliseconds from a common clock, one row per stereo pair in video presentation order. The tracker checks both timelines and rejects pairs more than 1 ms apart. The left timestamp is used for the trajectory. The original single-column format also works. In that format the tracker checks the MP4 presentation timestamps against each other. Identical presentation timestamps can conceal shifted image content if a recording tool regenerated them.

After camera registration, the tracker estimates a constant offset from visual rotations within a ±60 ms search range. It reports the offset as the value added to a camera timestamp to query the IMU. Once it finds an identifiable offset, the same alignment and rate-bias correction apply to bundle adjustment and pose filling. IMU timestamps must be strictly increasing. Gyro constraints stop at a sample gap longer than 2.5 times the median IMU interval.

## Benchmark with make

Run `make` to list the targets. `make bench` builds the tracker and scores the fixed tracker on seq01–seq09 in `data/dataset_extracted`. It writes each recording to `data/results/SEQ` and the combined report to `data/results/report.md`. The report includes position RMSE in the **Pos RMSE (mm)** column.

```sh
make bench                                   # seq01–seq09
make bench 1 2 3                             # seq01–seq03
make bench 4-7 OUT=data/results/range
make bench-all                               # all 20 recordings
make report 1-10 OUT=results/ensemble        # table for existing outputs, without re-running
make view 3                                  # open the viewer, tracking seq03 first if needed
make view 1 2 3                              # one viewer window per recording
```

The scorer reads the supplied reference poses after tracking. [Benchmark notes](docs/benchmarks.md#single-configuration-rust-benchmark)

Give recordings as numbers (`3`), ranges (`4-7`), comma lists (`1,5,9`), names (`seq04`) or groups (`scored`, `labeled`, `unlabeled`, `all`). Without a selection, `bench` and `report` use `SEQS=scored` and `view` uses `SEQ=1`. Each tracker log is kept in `OUT/SEQ/track.log`. Set `VERBOSE=1` to stream the logs.

## Submission

Task 1 takes `submission_task1_<team name>.zip` with ten files at the archive root, `seq11.txt` through `seq20.txt`. Each file has one line per video frame in `timestamps.csv` order. Each line is `timestamp_ms tx ty tz qx qy qz qw`, with translation in meters and a unit quaternion in x, y, z, w order.

```sh
make submit TEAM_NAME=accidentally-good
make submit 13 TEAM_NAME=accidentally-good
make submit TEAM_NAME=accidentally-good FROM=data/submission
```

`make results` does the same as `make submit`. The tracker writes its trajectories under `data/submission/SEQ`. The packager checks the pose count, matches timestamps within 1 µs, and verifies finite coordinates and unit quaternions. It writes the exact CSV timestamps into the ZIP. Use `SUBMISSION` to choose a different directory while keeping the required filename.

## View a reconstruction

```sh
cargo run --release --locked --no-default-features --features viewer --bin view -- \
    data/results/seq01 /path/to/dataset_extracted/seq01
```

Pass the tracker output directory and the corresponding recording directory. The viewer uses the recording's `calibration.json` to draw the selected frame's left and right camera frustums along the estimated trajectory. The camera pair is synchronized with both recorded camera feeds. Use **Video** to show or hide the feeds, and drag the grip between the feeds and the 3D view to resize the sidebar. The 3D view runs without OpenCV. Video playback uses FFmpeg on `PATH`.

Drag to orbit, right-drag to pan, and scroll to zoom. The viewer opens in **Fit scene** (**R**), looking along the first left camera’s optical axis. Use **Fit rig** (**F**) to frame the path and cameras. Drag the timeline to scrub, use the arrow keys to step by one frame, and press **Space** to play or pause.

The viewer samples landmark colors from the original stereo videos as they load, using the point cloud's stored colors when a matching pixel is unavailable. Yellow marks connect the selected frame's measured pixels to their landmarks in the 3D cloud. Use **Point cloud** to hide or show the landmarks and their yellow overlays. Use **Grayscale** above the camera feeds to compare both videos in color and monochrome.

## Score two files

```sh
cargo run --release --locked --no-default-features --bin score -- reference.csv estimate.csv
```

CSV and whitespace-delimited challenge files use the same eight columns. A header is optional. The scorer matches each reference timestamp within 1 ms and fills gaps using the last matched pose, using the first match for leading gaps. It rigidly aligns positions and independently aligns orientations before reporting mean errors, position and orientation RMSE, and timestamp coverage. The standalone scorer only needs Rust.

Pass `--worst-frames 10` to append the ten timestamps with the largest aligned position errors. Each row gives the timestamp in milliseconds, position error in millimeters, and orientation error in degrees.

The position scale factor is fitted on unique timestamp matches. A factor below 1 means the estimate is too large, and a factor above 1 means it is too small.

## How tracking works

1. FFmpeg decodes both videos to grayscale in batches. The tracker keeps descriptors and keypoint intensities and releases each batch of decoded frames. It matches the left and right image at each timestamp. Across timestamps, it matches every frame to the next 15 and matches every fifth frame to every later keyframe. Each timestamp pair is processed once using all four camera combinations (left–left, left–right, right–left, and right–right).
2. The matcher keeps reciprocal matches that pass a nearest-neighbor ratio test. Metal computes each descriptor distance once for both search directions. The CPU path reuses a search index per image. Stereo calibration and OpenCV verify the matches, then observations of the same image point form tracks.
3. The tracker triangulates an initial metric map from stereo. It registers each rig pose using OpenCV PnP with 3D landmarks seen by either camera. It adds landmarks as more cameras register.
4. Global bundle adjustment jointly refines rig poses, landmarks, intrinsics, and the right camera's principal-point offset. Each fit uses Huber loss per image measurement, weights RootSIFT observations by keypoint size, and stops when an accepted step improves the objective by at most 0.01%. Two chi-square outlier checks each trigger a refit if they remove observations. Calibrated gyro rotations can constrain the solve. The tracker fills remaining pose gaps and exports the reconstruction.

Run `cargo test --release --locked` for scoring and tracking tests, including synthetic stereo and gyro timing regressions. GitHub Actions runs the checks on Linux and macOS.

The benchmark notes include historical results and the KLT and RootSIFT accuracy investigation. [Recording benchmarks](docs/benchmarks.md)
