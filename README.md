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

Pass `--refine-radial-distortion` to fit and report a residual `k1` for each rectified camera. Bundle adjustment applies `1 + k1 * r²` to normalized image coordinates, with a prior centered at zero.

### Sensor timestamps

For new recordings, use the header `timestamp_ms,right_timestamp_ms` in `timestamps.csv`. Write left and right capture times in milliseconds from a common clock, one row per stereo pair in video presentation order. The tracker checks both timelines and rejects pairs more than 1 ms apart. The left timestamp is used for the trajectory. The original single-column format also works. In that format the tracker checks the MP4 presentation timestamps against each other. Identical presentation timestamps can conceal shifted image content if a recording tool regenerated them.

After camera registration, the tracker estimates a constant offset from visual rotations within a ±60 ms search range. It reports the offset as the value added to a camera timestamp to query the IMU. Once it finds an identifiable offset, the same alignment and rate-bias correction apply to bundle adjustment and pose filling. IMU timestamps must be strictly increasing. Gyro constraints stop at a sample gap longer than 2.5 times the median IMU interval.

## Benchmark with make

Run `make` to list the targets. `make bench` builds the tracker, runs it on the labeled recordings in `data/dataset_extracted` and writes the outputs to `data/results/SEQ`. A progress line shows the overall bar, the elapsed time, the ETA and the tracker's current stage. Each finished recording prints its runtime and errors. At the end a Markdown table lists runtime, mean, max and RMSE errors and scale per recording, with means, and the run saves it to `data/results/report.md`.

```sh
make bench                                   # seq01–seq10
make bench 1 2 3                             # seq01, seq02, seq03
make bench 4-7 OUT=data/results/exp1 TRACK_FLAGS=--refine-radial-distortion
make bench-all                               # all 20; unlabeled recordings get runtime only
make report 1-10 OUT=results/ensemble        # table for existing outputs, without re-running
make view 3                                  # open the viewer, tracking seq03 first if needed
make view 1 2 3                              # one viewer window per recording
```

Give the recordings as words after the target: numbers (`3`), ranges (`4-7`), comma lists (`1,5,9`), names (`seq04`) or `labeled`, `unlabeled` and `all`. Without them `bench` and `report` use `SEQS` (default `labeled`) and `view` uses `SEQ` (default `1`). Each tracker log is kept in `OUT/SEQ/track.log`, and `VERBOSE=1` streams it instead of the progress line.

## Submission

The challenge asks for a `trajectory.txt` for each of the ten recordings issued without one (seq11–seq20). Each file needs one line per video frame, in the same order and with the same timestamps as that recording's `timestamps.csv`. Each line is `timestamp_ms tx ty tz qx qy qz qw`, with translation in meters and the quaternion in x, y, z, w order.

```sh
make submit                                  # track seq11–seq20, check them, write data/submission.zip
make submit 13                               # re-track only seq13, then check and zip all ten again
make submit FROM=results/ensemble            # check and zip existing outputs instead of tracking
```

`make results` does the same as `make submit`. The tracker outputs go to `data/submission/SEQ`. The check confirms that every file has one pose per frame, matching timestamps within 1 µs, eight finite numbers per line and a unit quaternion. The zip is written only if all ten files pass, and it holds `seqNN/trajectory.txt` for each recording. The challenge slides don't say how to hand the files in.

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

The position scale factor is fitted on unique timestamp matches. A factor below 1 means the estimate is too large, and a factor above 1 means it is too small.

## How tracking works

1. FFmpeg decodes both videos to grayscale in batches. The tracker keeps descriptors and keypoint intensities and releases each batch of decoded frames. It matches the left and right image at each timestamp. Across timestamps, it matches every frame to the next 15 and matches every fifth frame to every later keyframe. Each timestamp pair is processed once using all four camera combinations (left–left, left–right, right–left, and right–right).
2. The matcher keeps reciprocal matches that pass a nearest-neighbor ratio test. Metal computes each descriptor distance once for both search directions. The CPU path reuses a search index per image. Stereo calibration and OpenCV verify the matches, then observations of the same image point form tracks.
3. The tracker triangulates an initial metric map from stereo. It registers each rig pose using OpenCV PnP with 3D landmarks seen by either camera. It adds landmarks as more cameras register.
4. Global bundle adjustment jointly refines rig poses, landmarks, intrinsics, and the right camera's principal-point offset. Each fit uses Huber loss per image measurement, weights RootSIFT observations by keypoint size, and stops when an accepted step improves the objective by at most 0.01%. Two chi-square outlier checks each trigger a refit if they remove observations. Calibrated gyro rotations can constrain the solve. The tracker fills remaining pose gaps and exports the reconstruction.

Run `cargo test --release --locked` for scoring and tracking tests, including synthetic stereo and gyro timing regressions. GitHub Actions runs the checks on Linux and macOS.

The benchmark report includes historical results for the previous tracking pipeline. [Recording benchmarks](docs/benchmarks.md)
