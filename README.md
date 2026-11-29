# Stereo trajectory tracking

**Millimeter-accurate 6-DoF motion for a handheld radar scanner, from stereo video and an IMU.**

![Viewer showing a reconstructed recording](docs/viewer.png)

_Our viewer: the estimated path with the reference overlaid, the stereo rig, the sparse 3D landmarks and the error for each frame on the timeline. Yellow marks what the cameras measure in the current frame._

## Inspiration

Airport body scanners see through clothing with a large, fixed antenna array. Rohde & Schwarz wants to bring this into a handheld device. A handheld radar has a small aperture, so each measurement only covers a patch, such as part of a torso or a bag. To image a larger surface, the operator sweeps the device and the patches are combined. That only works if the device knows exactly where it was and how it was turned for every patch: Patch + Pose = Image. GPS is too coarse indoors, so the pose has to come from the device itself, a stereo camera with a built-in IMU.

## What it does

The challenge provides 20 recordings of a hand-moved stereo camera with IMU data and calibration, half of them with a reference trajectory. Our tracker takes a recording and estimates the position and orientation of the device for every video frame, at real-world scale, and builds a sparse 3D point cloud of the scene along the way. A viewer replays the reconstruction next to both camera feeds, so you can scrub through a recording and see where the error comes from.

## How we built it

The tracker is an offline stereo structure-from-motion pipeline written in Rust:

1. **Features:** we detect up to 550 RootSIFT keypoints in every left and right image.
2. **Matching:** we match the two cameras at each timestamp, each frame to its neighbors, and keyframes to each other so revisited areas get linked. Matching runs on the GPU with Metal, and matches chain into tracks across many frames.
3. **Mapping:** stereo triangulation with the known baseline gives a map in meters from the start, and PnP registers each camera pose against it.
4. **IMU sync:** we estimate the time offset between camera and IMU, then use the gyro to constrain the rotation between frames.
5. **Bundle adjustment:** one global solve refines all poses, landmarks and a small correction to the camera calibration together, with a robust loss and two rounds of outlier rejection.

## Challenges we ran into

Millimeters are unforgiving. At this accuracy, small calibration errors show up in the result, so we refine the calibration inside the solve instead of trusting it as given. Camera and IMU timestamps are offset by up to tens of milliseconds, and the gyro only helped once we estimated that offset. Wrong matches also pull poses off, so every match is checked against the stereo geometry and outliers are removed during the solve. Finally, settings that helped on one recording often hurt on another. We chose one configuration on five recordings and checked it on four others. Along the way we also tried KLT feature tracking, but it was less accurate than plain RootSIFT matching, so the final tracker leaves it out.

## Accomplishments that we're proud of

On the ten labeled recordings, the tracker reaches a median position error of 1.42 mm and a median orientation error of 0.17°, and nine of them stay below 2.2 mm. Every frame gets a tracked pose, with no gaps. We're also proud of the viewer, which shows the trajectory, the point cloud and both camera feeds in sync, with the error for each frame on the timeline.
