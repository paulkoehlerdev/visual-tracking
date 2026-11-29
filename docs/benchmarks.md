# Recording benchmarks

The current benchmark uses one Rust tracker for all recordings. The historical sub-millimeter experiments below used different settings for each scored recording, selected using its reference trajectory. Those scores describe fits to those particular recordings. The Python recipes apply to the archival implementation at `016ae83`.

Benchmarks ran on an Apple M2 MacBook Air. Rust times include video decoding, tracking, bundle adjustment, and export with the release build and Metal stereo matching. The Python timings are from the existing optimized tracker in the separate optimization worktree and measure tracking and bundle adjustment. Seq01 uses a fresh Python run. Seq04 uses the faster saved CPU run.

Median time per recording fell from 45.35 s to 14.94 s. All 20 recordings ran faster. The Rust runs exported a pose for every input timestamp and a sparse PLY point cloud.

| Recording | Python (s) | Rust (s) | Mean position, Python → Rust (mm) | Mean orientation, Python → Rust (°) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | 34.79 | 11.97 | 1.314 → 1.342 | 0.1601 → 0.1598 |
| seq02 | 44.75 | 18.46 | 1.551 → 1.468 | 0.1196 → 0.1224 |
| seq03 | 45.18 | 16.16 | 0.970 → 0.919 | 0.2565 → 0.2547 |
| seq04 | 29.97 | 12.11 | 1.331 → 1.323 | 0.2431 → 0.2451 |
| seq05 | 42.33 | 23.05 | 1.062 → 1.140 | 0.0811 → 0.0852 |
| seq06 | 52.60 | 15.07 | 0.980 → 0.959 | 0.0747 → 0.0739 |
| seq07 | 56.63 | 14.81 | 1.280 → 1.281 | 0.0875 → 0.0855 |
| seq08 | 58.31 | 16.95 | 1.563 → 1.557 | 0.1702 → 0.1685 |
| seq09 | 47.29 | 16.17 | 1.999 → 1.933 | 0.1498 → 0.1415 |
| seq10 | 37.85 | 15.98 | 7.922 → 6.399 | 0.6391 → 0.4020 |
| seq11 | 43.18 | 14.80 | — | — |
| seq12 | 45.52 | 17.56 | — | — |
| seq13 | 48.68 | 13.11 | — | — |
| seq14 | 49.39 | 12.46 | — | — |
| seq15 | 51.52 | 13.45 | — | — |
| seq16 | 50.47 | 14.01 | — | — |
| seq17 | 48.61 | 13.45 | — | — |
| seq18 | 41.54 | 18.20 | — | — |
| seq19 | 29.68 | 14.12 | — | — |
| seq20 | 38.72 | 16.11 | — | — |

Across seq01–seq10, mean position error fell from 1.997 mm to 1.832 mm and mean orientation error fell from 0.1982° to 0.1739°. Some individual errors increased, by up to 0.078 mm or 0.0041°. Seq11–seq20 have no reference trajectories.

The Rust outputs also improved both errors against the current main checkout’s weighted IMU notebook path on two runs using cached SIFT features. For seq01, the Python result was 1.435 mm and 0.1617°. For seq04, it was 1.355 mm and 0.2584°.

On seq04, the Rust CPU backend took 21.43 s and the Metal backend took 12.11 s.

## Follow-up for sparse revisits

Seq10 covers about 1.1 m in its widest direction. Only five landmarks were observed at least 84 frames apart, compared with 2,343 on seq03. The longer scan and sparse revisits give the optimizer fewer opportunities to correct accumulated drift.

When a recording has few revisit tracks, the bundle adjustment gives two-frame landmarks one-tenth of their original weight. On seq10, mean position error fell from 6.399 mm to 5.941 mm and mean orientation error fell from 0.4020° to 0.3667°. The peak position error was 18.19 mm, compared with 18.17 mm.

The follow-up reran seq01–seq10 and seq19. The trajectories and point clouds for seq01–seq09 and seq19 were byte-identical to the previous outputs. All 601 seq10 poses used the original timestamps and required zero interpolation.

## Camera and IMU synchronization

The before and after runs used the Metal stereo backend and RootSIFT on all 20 recordings. Both exported all 12,031 camera timestamps in order with zero filled poses. The corrected tracker fitted an offset for every sequence and formed 12,001 gyro constraints across 12,011 consecutive pose pairs.

On the ten labeled sequences, mean position error went from 1.783 mm to 1.767 mm and mean orientation error went from 0.1700° to 0.1710°. On seq10, mean position error fell from 5.947 mm to 5.765 mm, while peak position error rose from 18.27 mm to 20.50 mm.

Median observed runtime was 37.6 s before and 33.4 s after. Other jobs shared the host during the runs, so the wall-clock timings reflect varying workstation load.

| Recording | Time before → after (s) | Fitted offset (ms) | Gyro constraints | Mean position before → after (mm) | Mean orientation before → after (°) |
| --- | ---: | ---: | ---: | ---: | ---: |
| seq01 | 15.89 → 62.20 | +4.00 | 599 | 1.313 → 1.323 | 0.1589 → 0.1586 |
| seq02 | 17.32 → 34.64 | +4.00 | 598 | 1.461 → 1.457 | 0.1221 → 0.1217 |
| seq03 | 19.53 → 59.11 | -29.50 | 600 | 0.917 → 0.916 | 0.2549 → 0.2546 |
| seq04 | 20.34 → 30.36 | +1.75 | 600 | 1.306 → 1.317 | 0.2466 → 0.2437 |
| seq05 | 23.13 → 35.82 | +2.00 | 600 | 1.146 → 1.137 | 0.0852 → 0.0858 |
| seq06 | 23.40 → 37.13 | -0.50 | 599 | 0.965 → 0.978 | 0.0744 → 0.0748 |
| seq07 | 30.27 → 38.13 | -2.25 | 600 | 1.288 → 1.279 | 0.0856 → 0.0852 |
| seq08 | 38.28 → 25.47 | -10.75 | 601 | 1.560 → 1.543 | 0.1681 → 0.1669 |
| seq09 | 48.78 → 25.18 | -10.00 | 601 | 1.930 → 1.957 | 0.1412 → 0.1429 |
| seq10 | 56.25 → 86.65 | -10.00 | 600 | 5.947 → 5.765 | 0.3631 → 0.3759 |
| seq11 | 50.66 → 34.67 | +3.50 | 600 | — | — |
| seq12 | 97.55 → 26.74 | -1.25 | 600 | — | — |
| seq13 | 76.21 → 45.87 | -36.00 | 601 | — | — |
| seq14 | 48.82 → 22.74 | -2.50 | 599 | — | — |
| seq15 | 56.09 → 29.06 | -11.25 | 601 | — | — |
| seq16 | 47.81 → 38.35 | -10.25 | 600 | — | — |
| seq17 | 32.73 → 27.80 | -12.25 | 601 | — | — |
| seq18 | 45.49 → 32.19 | -11.75 | 601 | — | — |
| seq19 | 30.53 → 27.83 | -10.00 | 600 | — | — |
| seq20 | 36.97 → 25.90 | +0.75 | 600 | — | — |

## Sub-millimeter KLT and RootSIFT investigation

The `codex/sub-mm-stereo` worktree starts at `3b4555f` and includes the source checkout's shared-landmark default for `--klt-rootsift`. The benchmark uses the same fixed-scale rigid position alignment as `score`. It reports RMSE and maximum Euclidean position error over every reference row. Seq10 was skipped. Seq11–seq20 have no reference trajectories and cannot be scored for position error.

The fresh seq01 control completed in 17.23 s on the Apple M2 with 601 of 601 poses tracked and reproduced the archived trajectory. Its position RMSE was 1.630 mm and its maximum was 5.399 mm. These are tracking times including decoding, registration, bundle adjustment, and export. Compilation is outside the measured time.

```sh
VT_BA_CAUCHY=0 make bench 1 OUT=data/submm-baseline TRACK_FLAGS=--klt-rootsift
target/release/score --worst-frames 8 data/dataset_extracted/seq01/trajectory.txt data/submm-baseline/seq01/trajectory.txt
```

`score --worst-frames` uses the same rigid alignment and frame matching as the aggregate score. It reports the largest residual magnitudes and their reference timestamps so a peak can be checked against the video, IMU, and reference.

### Seq01 reference checks

- The first two reference poses, 33.360 ms apart, are identical. The stereo estimate moves 5.633 mm over this interval with both frames visually tracked. The second frame contributes the largest baseline error, 5.399 mm. Any two estimates separated by 5.633 mm must have a peak error of at least 2.816 mm against a single repeated position, by the triangle inequality.
- At 1.233 s, between frames 36 and 37 using zero-based indices, the reference reports a 0.986° turn. A stereo-only replay with the gyro weight set to zero reports 0.095°. That replay also reproduced the 5.63 mm displacement of the opening frames. Integrating the raw rates over the timestamp interval using the fitted +2.25 ms camera-to-IMU offset gives 0.088°. The latter uses the norm of the integrated rotation vector over one frame interval.
- Excluding the first two seconds as a diagnostic and refitting a fixed-scale rigid alignment gives 1.325 mm RMSE for the remaining frames. The release benchmark includes the full sequence.

```sh
VT_BA_CAUCHY=0 VT_GYRO_W=0 make bench 1 OUT=data/submm-experiments/visual-only-01 TRACK_FLAGS=--klt-rootsift
```

### Seq01 ablations

| Change | Position RMSE (mm) | Max position error (mm) | Runtime (s) |
| --- | ---: | ---: | ---: |
| Shared-landmark hybrid control | 1.630 | 5.399 | 17.23 |
| Tighter bundle convergence | 1.632 | 5.393 | 81.58 |
| Huber transition at 0.6 reported pixel standard deviations | 1.580 | 5.599 | 24.87 |
| Affine patch refinement before bundle, refined pixel sigma 0.30 | 1.552 | 5.841 | 60.62 |
| 640 active KLT tracks and 1,200 RootSIFT features per keyframe | 1.606 | 5.802 | 97.97 |
| Right rotation and baseline direction refinement | 1.631 | 5.636 | 59.72 |
| Right rotation, baseline direction, and radial refinement | 1.629 | 5.475 | 112.84 |
| Pose-guided stereo KLT revisits | 1.641 | 5.735 | 26.79 |
| Temporal correlation weights over four frames | 1.714 | 5.655 | 35.08 |
| Revisits plus temporal correlation weights | 1.712 | 5.845 | 27.52 |
| 9 × 9 KLT tracking window | 1.847 | 5.952 | 27.99 |
| 21 × 21 KLT tracking window | 1.588 | 5.751 | 43.06 |
| Spatially dispersed corner seeding | 1.717 | 5.427 | 28.12 |
| 1 px shared-landmark attachment radius | 1.693 | 6.058 | 28.53 |
| Per-landmark stereo offset with a 0.25 px zero-centered prior | 1.672 | 5.345 | 33.37 |
| Affine patch refinement after bundle, refined pixel sigma 0.45 | 1.562 | 5.723 | 38.81 |
| Cross-validated gyro calibration and gyro weight 1,800 | 1.630 | 5.399 | 23.98 |
| KLT patch-gradient localization weights | 1.638 | 5.523 | 25.26 |
| Independent stereo recheck with 0.45 px disparity tolerance | 1.678 | 5.324 | 24.72 |
| Final Cauchy pass at 0.8 after Huber initialization at 1.7 | 1.557 | 5.636 | 37.93 |
| Post-fit patch refinement with estimated local surface normals | 1.566 | 5.735 | 54.77 |
| Precise SIFT octave upscaling | 1.608 | 6.200 | 35.21 |
| Pre-fit affine patch alignment plus stronger Huber | 1.532 | 5.825 | 37.93 |

Some exploratory runs shared CPU and Metal resources. Use the serial suite timings to judge the runtime ceiling. The high-density variant increases the number of candidate measurements. Because fewer matches yield valid 3D information than the number proposed, higher density is useful only when it supplies independent geometric constraints.

- A lower Huber transition limits the influence of large standardized pixel residuals caused by incorrect links, occlusions, or imperfect image formation. Tighter termination tests whether the optimization was still descending when the baseline stopped. [Huber, 1964](https://doi.org/10.1214/aoms/1177703732)
- Affine patch alignment models local perspective and intensity changes. The smaller temporal window reduces pixels contributed by neighboring depths. A larger window incorporates more gradients and can yield a better-conditioned flow solution. Both scales were tested because the balance depends on texture and scene depth. [Shi and Tomasi, 1994](https://cecas.clemson.edu/~stb/klt/shi-tomasi-good-features-cvpr1994.pdf)
- Stereo calibration refinement allowed three small angles for the right camera's orientation and two for its baseline direction, holding the baseline length fixed. This tested whether residual vertical disparity could indicate small rectification errors that affect triangulation. [Scharstein et al., 2014](https://elib.dlr.de/90624/1/ScharsteinEtal2014.pdf)
- Stereo revisits used recovered poses to find past or future frames viewing the same scene region. The experiment projected each stereo landmark, tracked from the source into the target using forward–backward KLT, and required stereo reprojection agreement. It added 9,511 stereo observations across 159 accepted pairs on seq01.
- Adjacent measurements on a single optical-flow track inherit correlated localization error. The temporal-weight experiment reduced each camera observation's influence by the sum of its neighboring linear correlation weights within four frames, including itself.
- The corner-seeding experiment ranked candidate pixels by distance to stronger corners and existing tracks. This gives underrepresented image regions more opportunity to constrain the pose. The tighter attachment experiment tested whether linking RootSIFT to neighboring KLT pixels inside 2.5 px led to ambiguous landmark associations. [Brown, Szeliski, and Winder, 2005](https://cs.nyu.edu/~fergus/teaching/comp_photo/readings/BrownSzeliskiWinder2005-MOPs.pdf)
- A separate accelerometer prototype fitted gravity and a constant sensor bias, included the calibrated IMU-to-camera lever arm, and compared integrated specific force with the second difference of stereo position. On seq01, the best tested RMSE was 1.617 mm at a 1.4 Hz transition, with a worsened 5.753 mm peak. Stronger fusion amplified slow gravity and acceleration errors. [Forster et al., 2017](https://arxiv.org/abs/1512.02363)

A constant per-landmark horizontal offset tested the hypothesis that the right image's initial patch correspondence introduced a disparity error shared by later observations. A Gaussian prior anchored the bias to zero and the solver marginalized it with the landmark coordinates. The lower peak came with a higher RMSE. Post-fit patch alignment used recovered geometry to initialize the affine warp and supplied the aligned pixels to a second bundle adjustment. Both patch stages lowered RMSE and increased the peak on seq01. The surface-normal extension estimated a plane from nearby reconstructed points and differentiated the projection through this plane. The intent was to reduce bias from assuming that the patch faced the camera. The measured result was close to the frontoparallel patch model.

A gyro calibration trial estimated small axis rotation, axis scale and bias corrections from camera rotations over eight-frame intervals. Fits on alternating time blocks had to lower the median angular residual on the other blocks. Seq01 passed with a 23.04 mrad correction and scale factors 0.9925, 0.9937, and 0.9980. At a higher gyro weight, the resulting position changes were below 0.002 mm RMSE on seq01, seq04 and seq08. [Rehder et al., 2016](https://timohinzmann.com/publications/icra_2016_rehder.pdf)

The localization-weight trial approximated patch-coordinate noise using the inverse of the smaller eigenvalue of the image gradient normal matrix. Larger gradients in two directions constrain a corner more precisely. It used a 0.45 px noise floor and improved seq08 to 3.376 mm RMSE and an 8.082 mm peak. The stereo recheck compared the ongoing right-image temporal flow with an independent right-image patch match every five frames. It rejected the right measurement when the disparities disagreed by more than 0.45 px. [Shi and Tomasi, 1994](https://cecas.clemson.edu/~stb/klt/shi-tomasi-good-features-cvpr1994.pdf)

Precise SIFT octave upscaling tested whether a more accurate mapping between pixel centers at successive pyramid scales would reduce systematic keypoint shifts. It increased the peak on seq01 and raised seq08 RMSE to 4.221 mm. The patch and stronger-Huber combination produced the best observed seq01 RMSE at the expense of a higher peak.

The Cauchy pass runs after Huber optimization has produced a map and the two rejection checks have filtered the observations. Its influence decreases for large residuals. A 0.8 scale still gives substantial influence to residuals near the projected position. On seq08 this reduced RMSE to 2.726 mm and the peak to 7.292 mm. [Ceres Solver robust loss definitions](https://ceres-solver.readthedocs.io/latest/nnls_modeling.html#lossfunction)

### Stronger Huber loss across the labeled recordings

The control uses the archived shared-landmark hybrid results. The stronger Huber variant changes the transition from 1.7 to 0.6 standardized pixels. All 5,413 timestamps matched and every pose had visual support. The variant improved position RMSE on eight of nine recordings and reduced the maximum on six.

| Seq | Control RMSE (mm) | Stronger Huber RMSE (mm) | Control max (mm) | Stronger Huber max (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| seq01 | 1.630 | 1.580 | 5.399 | 5.599 | 24.87 |
| seq02 | 1.648 | 1.610 | 3.521 | 3.456 | 34.78 |
| seq03 | 1.326 | 1.193 | 5.598 | 5.719 | 31.79 |
| seq04 | 1.741 | 1.647 | 4.592 | 3.855 | 29.74 |
| seq05 | 1.373 | 1.326 | 2.811 | 2.718 | 34.27 |
| seq06 | 1.496 | 1.320 | 2.986 | 2.851 | 25.62 |
| seq07 | 1.197 | 1.177 | 2.899 | 2.867 | 26.67 |
| seq08 | 3.811 | 3.020 | 8.915 | 7.718 | 31.60 |
| seq09 | 1.628 | 1.665 | 3.150 | 3.736 | 25.28 |
| Mean | 1.761 | 1.615 | 4.430 | 4.280 | 29.40 |

```sh
VT_BA_CAUCHY=0 VT_HUBER=0.6 make bench 1-9 OUT=data/submm-experiments/robust-suite TRACK_FLAGS=--klt-rootsift
```

### Disparity and revisits on seq08

For rectified stereo, depth is proportional to the inverse of corrected disparity. A horizontal offset therefore has a larger relative effect at long range, where disparity is small. The original seq08 fit used a correction of −0.4477 px and estimated a path 2.4% larger than the supplied reference under a scale-fit diagnostic. Each of the other eight original fits used a correction whose magnitude was under 0.115 px. This motivated a trial that kept the correction close to the supplied calibration, and a separate trial that also added far-apart observations of landmarks already in the map.

| Seq08 experiment | Position RMSE (mm) | Max position error (mm) |
| --- | ---: | ---: |
| Original shared-landmark hybrid | 3.811 | 8.915 |
| Stronger Huber | 3.020 | 7.718 |
| Final Cauchy | 2.726 | 7.292 |
| Stronger Huber with the disparity correction held near zero | 2.654 | 7.176 |
| Pose-guided revisits with the disparity correction held near zero | 2.250 | 6.593 |
| Final Cauchy with revisits and the disparity correction held near zero | 1.944 | 6.109 |

The revisit and near-fixed-disparity trial took 46.93 s on seq08. It also gave 1.244 mm RMSE on seq03, 1.664 mm on seq04, and 1.264 mm on seq06. The disparity constraint used a prior coefficient of 1,000,000 on the right horizontal center offset. That coefficient tests trust in the supplied calibration for this rig. The prior remains tunable in the tracker.

The combined trial completed in 25.20 s. A fresh run with the retained code reproduced the trajectory byte for byte in 27.15 s and added 12,096 stereo observations across 183 frame pairs. It keeps the robust image loss and gives the solver longer-range constraints from direct stereo patch matches. The revisit option keeps every tenth stereo frame, ranks candidate frames by their relative pose, and checks at most three source frames per target. The prior and revisit option can be reproduced together as follows.

```sh
VT_KLT_REVISITS=1 VT_PRIORS=30,30,30,30,1000000 make bench 8 OUT=data/submm-experiments/combined08 TRACK_FLAGS=--klt-rootsift
```

A seq06 control using the repository's all-camera RootSIFT mode, affine patch refinement at 0.45 px, and Huber at 1.0 gave 1.017 mm RMSE and a 2.585 mm peak in 106.36 s. This mode had 63,793 image pairs. Adding the Cauchy cleanup to the same RootSIFT setup gave 1.023 mm RMSE and a 2.555 mm peak in 107.39 s. It further reduced the peak and slightly raised RMSE. The hybrid remains the primary configuration because it uses fewer image pairs and leaves more runtime margin.

A Huber transition of 1.0 was also tested on seq09. It gave 1.624 mm RMSE and a 3.508 mm peak in 28.94 s. The 0.8 Cauchy cleanup gave better results for both metrics on that recording.

### Selected default across seq01–seq09

The KLT and RootSIFT default uses Huber at 1.7 standardized pixels for the initial map and the outlier passes. The final bundle pass uses Cauchy at 0.8. A regression test checks that the solver applies the derivative of the same objective it evaluates. The full benchmark fed the tracker videos, timestamps, calibration, and IMU data in separate input directories. Only scoring read the reference trajectories.

| Seq | Control RMSE (mm) | Final RMSE (mm) | Control max (mm) | Final max (mm) | Final runtime (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| seq01 | 1.630 | 1.557 | 5.399 | 5.636 | 24.81 |
| seq02 | 1.648 | 1.598 | 3.521 | 3.483 | 25.15 |
| seq03 | 1.326 | 1.163 | 5.598 | 5.851 | 24.08 |
| seq04 | 1.741 | 1.653 | 4.592 | 3.940 | 23.56 |
| seq05 | 1.373 | 1.307 | 2.811 | 2.701 | 23.52 |
| seq06 | 1.496 | 1.274 | 2.986 | 2.787 | 25.58 |
| seq07 | 1.197 | 1.199 | 2.899 | 2.858 | 26.21 |
| seq08 | 3.811 | 2.726 | 8.915 | 7.292 | 26.87 |
| seq09 | 1.628 | 1.601 | 3.150 | 3.231 | 28.60 |
| Mean | 1.761 | 1.564 | 4.430 | 4.198 | 25.38 |

The selected default reduced RMSE on eight of nine recordings. The largest peak across the suite fell from 8.915 to 7.292 mm. Peaks rose on seq01, seq03 and seq09, and seq07 RMSE rose by 0.002 mm. The slowest run took 28.60 s. All 5,413 camera timestamps matched and every pose had visual support. The closest default result to the target was 1.163 mm on seq03. After adding the opt-in revisit code, default replays of seq01 and seq08 reproduced these benchmark trajectories byte for byte.

```sh
make bench 1-9 OUT=data/submm-final TRACK_FLAGS=--klt-rootsift
```

### Seq06 below 1 mm with RootSIFT

The existing all-camera RootSIFT mode crossed the target with 500 features, a 1.0 Huber transition, and a 0.30 px standard deviation for successfully refined patches. Reducing the feature limit lowers descriptor pair comparisons and concentrates on stronger SIFT responses. A smaller standard deviation gives more influence to subpixel matches that passed the affine alignment checks. This experiment changed both settings together.

The two runs produced byte-identical trajectories. The full sequence scored 0.999400 mm RMSE and 2.473258 mm maximum position error. Runtimes were 82.23 s and 89.36 s. All 601 poses had visual support. The 700-feature comparison gave 1.017 mm RMSE in 106.36 s with the 0.45 px patch setting.

```sh
VT_FEATURES=500 VT_REFINE=1 VT_REFINE_SIGMA=0.30 VT_HUBER=1.0 VT_BA_CAUCHY=0 \
  make bench 6 OUT=data/submm-experiments/rootsift-six-500 TRACK_FLAGS=
```

### Profile transfer and fixed-observation checks

The 500-feature RootSIFT settings gave 1.056412 mm RMSE and a 5.935501 mm peak on seq03 in 116.36 s. A second test reduced the local pairing window from 15 to 8 frames and increased the distant keyframe stride from 5 to 12. This reduced the number of scheduled image pairs from 63,793 to 24,789. The smaller graph gave 1.073 mm RMSE and a 6.019 mm peak in 117.17 s during other experiments. The current schedule retains the lower errors.

The combined Cauchy, revisit and disparity-prior profile gave 1.171 mm RMSE and a 2.705 mm peak on seq07 in 37.06 s. The selected default gave 1.199 mm RMSE and a 2.858 mm peak there.

To isolate solver effects, the replay saved the reconstructed poses and patch-refined pixel observations before bundle adjustment. It reused those inputs while changing loss scales, focal-length priors, residual radial distortion, and relative left/right measurement confidence. It reproduced the seq01 patch-plus-Huber result at 1.532379 mm RMSE and a 5.825212 mm peak. The best replay RMSE on seq01 was 1.512473 mm with residual radial distortion and a 0.6 Cauchy scale. Its peak was 5.861805 mm. Giving the right images 1.4 times their original pixel standard deviation yielded 1.513814 mm RMSE and a 5.810556 mm peak. The weighting tests ask whether the two cameras' patch localization uncertainties differ. The radial fit tests a position-dependent projection error. The replay figures characterize solver behavior with fixed visual measurements.

The 500-feature seq05 transfer reached the 120 s cap under concurrent load. The isolated run completed in 77.39 s with 1.143 mm RMSE and a 2.640 mm peak.

On seq08, adding affine patch alignment to the revisit profile gave 1.763 mm RMSE and a 5.817 mm peak in its capture run. The fixed-observation replay screened tighter robust losses, relative camera weights, and the radial model. A fresh end-to-end run of the selected profile gave 1.698206 mm RMSE and a 5.709080 mm peak in 24.76 s. The scale fitted for diagnosis was 0.99823. The supplied calibration and reference were kept as recorded.

```sh
VT_KLT_REVISITS=1 VT_PRIORS=30,30,30,30,1000000 VT_REFINE=1 VT_REFINE_SIGMA=0.45 \
  VT_HUBER=1.7 VT_BA_CAUCHY=0.6 make bench 8 OUT=data/submm-revisit-release-patches \
  TRACK_FLAGS="--klt-rootsift --refine-radial-distortion"
```

### Best measured end-to-end runs by sequence

These are the retained end-to-end profiles, selected for positional RMSE, peak error, and runtime. The times are from serial benchmark runs on the original recordings. The [suite runner](#sub-millimeter-scored-suite) contains the exact settings. The default configuration's full-suite comparison is above.

| Seq | Profile | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Fixed-map resection and seven tangent fits with different surface and temporal supports | 0.986811 | 4.020825 | 21.32 |
| seq02 | Fitted-center map resection and local-linear plane depth | 0.995344 | 2.121168 | 27.01 |
| seq03 | Symmetric row confidence, plane depth, and row-weighted tangent fit | 0.943510 | 3.971303 | 22.02 |
| seq04 | Right-anchor hybrid, joint pose and map resection, and local surface depth | 0.967716 | 2.106381 | 47.16 |
| seq05 | 400-feature RootSIFT with patch refinement and four-view stereo translation refinement | 0.991984 | 2.419658 | 82.45 |
| seq06 | 500-feature RootSIFT with patch refinement and plane depth | 0.988344 | 2.293199 | 81.16 |
| seq07 | Right-anchor hybrid with time-bracketed stereo revisits, row and patch confidence, and plane depth | 0.913872 | 2.149834 | 30.63 |
| seq08 | Right-anchor revisit hybrid, adaptive patch uncertainty, and four row-weighted tangent fits | 0.969240 | 4.120805 | 31.60 |
| seq09 | Joint stereo pose refinement, photometric plane depth, and four tangent fits | 0.957908 | 2.076247 | 59.21 |

All nine scored recordings meet the sub-1 mm RMSE target. The highest peak among the selected trajectories is 4.121 mm on seq08.

The selected runs tracked all 5,413 reference timestamps visually and finished within two minutes each. The latest release build passed all 28 tests. Seq11–seq20 also ran through the original sensor files within the runtime limit. Their folders do not include reference trajectories. Seq10 was skipped.

## Consistency of visual correspondences

The next seq01 trials held the stereo-and-bundle pipeline fixed and changed how image observations were accepted. The temporal-anchor trial ran Lucas–Kanade again from a patch up to six frames old, initialized at the chained estimate. Direct alignment can prevent interpolation and occlusion errors from accumulating over consecutive short steps. The multi-view patch trial aligned two additional patches to the middle template, then averaged proposals that agreed within 0.55 px. Multiple views can reduce sensitivity to a distorted template and recover an observation when the two secondary proposals agree. [Shi and Tomasi, 1994](https://cecas.clemson.edu/~stb/klt/shi-tomasi-good-features-cvpr1994.pdf) [Lindenberger et al., 2021](https://arxiv.org/abs/2108.08291)

The plane trial detected a dominant flat surface in the optimized stereo landmarks with a 4 mm inlier gate. A final bundle pass added a soft 2 mm point-to-plane residual. The proposed factor uses the shape of a rigid flat surface to constrain landmark depth along its normal. It found 881 landmarks on the default map and 999 on the patch-refined map. [Szeliski and Torr, 1998](https://www.microsoft.com/en-us/research/publication/geometrically-constrained-structure-from-motion-points-on-planes-2/)

| Seq01 trial | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: |
| Default control | 1.557 | 5.636 | 24.81 |
| Temporal anchors with the default fit | 1.600 | 5.859 | 18.01 |
| Temporal anchors with patch refinement and stronger Huber | 1.572 | 5.629 | 18.26 |
| Multi-view patch alignment with stronger Huber | 1.532 | 5.862 | 17.93 |
| Plane prior with the default fit | 1.555 | 5.707 | 17.77 |
| Plane prior with patch refinement and stronger Huber | 1.529 | 5.822 | 18.23 |
| One supporting third view for distant keyframe links | 1.525 | 5.617 | 17.45 |
| Three supporting third views | 1.517 | 5.609 | 17.34 |
| Eight supporting third views | 1.559 | 5.941 | 17.24 |
| Three supporting third views with patch refinement and stronger Huber | 1.543 | 5.935 | 17.88 |

The retained `VT_KLT_CYCLE_SUPPORT` option checks correspondence cycles after pairwise geometric verification and before joining landmark tracks. A link over more than ten frames must connect two pixels that match the same pixel in the configured number of other views. The support is counted in the original verified graph. Short links continue to seed tracks where few keyframes see a point. Three supporting views removed 9,340 of 192,681 candidate links on seq01 and reduced both position metrics in the unrefined profile. Stronger filtering removed useful coverage. [Tron et al., 2017](https://openaccess.thecvf.com/content_ICCV_2017/papers/Tron_Fast_Multi-Image_Matching_ICCV_2017_paper.pdf)

```sh
VT_KLT_CYCLE_SUPPORT=3 make bench 1 OUT=data/submm-experiments/keyframe-cycles-3 TRACK_FLAGS=--klt-rootsift
```

### Seq01 repeatability checks

The first check split the patch-refined map into two disjoint randomized sets of landmarks and optimized a trajectory from each set. Those trajectories agreed to 0.480 mm RMSE with a peak difference of 1.197 mm after the same rigid alignment used by the scorer. Their reference RMSEs were 1.566 and 1.523 mm. This measures repeatability conditional on shared calibration, initialization, and projection assumptions. Reweighting the full observation set by track lifetime, landmark depth, and stereo support tested whether particular measurements dominated the residual. Giving deeper landmarks greater influence brought RMSE from 1.532 to 1.520 mm and the peak from 5.825 to 5.807 mm in the fixed-observation replay. The selected tracker continues to use the existing measurement weighting.

The second check reversed the losslessly stored luma frames and timestamps and negated the reversed gyro rates. The tracker processed both directions independently. Restoring chronological order and rigidly aligning the two estimates gave an inter-run RMSE of 0.554 mm and a peak difference of 1.160 mm. The backward trajectory scored 1.659 mm against the supplied reference. Their mean trajectory scored 1.585 mm with a 5.667 mm peak. Preparation, both tracking passes, and averaging took 85.45 s together on this run. This tests how much the order of feature propagation and match verification contributes to the residuals.

### Keyframe consistency across seq01–seq09

Three supporting views improved RMSE on five sequences compared with the default hybrid runs. The largest improvement in peak error was on seq04, where it fell from 3.940 to 3.441 mm. On seq08, adding this filter to the selected revisit and radial fit raised RMSE from 1.698 to 1.720 mm and the peak from 5.709 to 5.835 mm. The default keeps the full verified pair graph. Every tested filter run visually tracked every timestamp.

| Seq | Default RMSE (mm) | Filtered RMSE (mm) | Default peak (mm) | Filtered peak (mm) | Filtered runtime (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| seq01 | 1.557 | 1.517 | 5.636 | 5.609 | 17.34 |
| seq02 | 1.598 | 1.551 | 3.483 | 3.475 | 20.56 |
| seq03 | 1.163 | 1.181 | 5.851 | 5.777 | 22.61 |
| seq04 | 1.653 | 1.648 | 3.940 | 3.441 | 23.49 |
| seq05 | 1.307 | 1.291 | 2.701 | 2.770 | 29.65 |
| seq06 | 1.274 | 1.233 | 2.787 | 2.630 | 30.77 |
| seq07 | 1.199 | 1.230 | 2.858 | 2.900 | 30.18 |
| seq08 | 2.726 | 2.879 | 7.292 | 7.541 | 23.82 |
| seq09 | 1.601 | 1.710 | 3.231 | 3.968 | 20.61 |

A fresh release build reproduced the filtered seq01 and seq04 trajectories byte for byte in 20.29 s and 21.38 s.

### Temporal residual diagnostics

Fixed five- to seventeen-frame quadratic fits tested whether high-frequency position jitter dominates the benchmark residuals. A five-frame fit lowered RMSE by at most 0.004 mm across the nine saved trajectories. It raised the peak on five. Applied to one seq01 landmark half at a time, it narrowed the disagreement with the other raw half from 0.480 to about 0.467 mm. Larger windows eventually reduced agreement with the other raw half, consistent with removing motion as well as observation noise. The tracker retains its direct pose estimates. [Savitzky and Golay, 1964](https://doi.org/10.1021/ac60214a047)

The published challenge slides specify one pose per frame and give the reference file format without describing the measurement method or its expected accuracy. The first two supplied poses are identical on five of the nine recordings. The table shows how much of the full-score squared position error accumulated during the first two seconds. The last column diagnoses the rest of each trajectory with a fresh rigid alignment. The official scores above include all timestamps, with the reference files as supplied. [Challenge slides, pages 11–12](R_S_HackaTUM_2026_Detailed_Challenge_Description_FULL.pdf)

| Seq | Identical first two reference poses | Peak frame, zero-based | Squared error in first two seconds | RMSE after two seconds (mm) |
| --- | --- | ---: | ---: | ---: |
| seq01 | yes | 1 | 40.8% | 1.189 |
| seq02 | no | 297 | 5.8% | 1.583 |
| seq03 | yes | 2 | 40.7% | 0.823 |
| seq04 | no | 564 | 19.2% | 1.518 |
| seq05 | no | 0 | 31.3% | 0.969 |
| seq06 | no | 212 | 7.0% | 1.014 |
| seq07 | yes | 276 | 4.3% | 1.205 |
| seq08 | yes | 34 | 32.1% | 1.359 |
| seq09 | yes | 593 | 3.5% | 1.649 |

For a separate visual check, SIFT matches supplied stereo depth at the first frame of each pair. Forward-backward KLT supplied pixel observations in the next frame. PnP with RANSAC and a final least-squares refinement estimated the relative pose using only those two timestamps. Each fit used 92 to 159 inliers and had a reprojection RMSE of 0.193 to 0.248 px. Between seq03 frames 39 and 40, this stereo-only fit gives 0.167° and integration of the recorded gyro rates gives 0.164°. The reference gives 1.202°. Between seq08 frames 34 and 35 the same estimates give 0.087° and 0.093°, and the reference gives 0.899°. The first two seq01 frames show 5.883 mm of displacement by the local stereo fit and have identical supplied poses. A camera and reference synchronization record or independently measured poses would help attribute these discrepancies.

A separate scale diagnostic fitted one translation scale to band-passed visual accelerations and integrated accelerometer samples. The fit included the calibrated IMU lever arm and a constant sensor bias. A useful geometric scale correction should be consistent across frequency bands. The fitted scales ranged from 0.924 to 0.974 at 0.6–3 Hz and from 0.540 to 0.827 at 2–6 Hz. Every fitted scale increased position RMSE. The tracker uses the supplied stereo baseline for metric scale. [Forster et al., 2017](https://arxiv.org/abs/1512.02363)

### RootSIFT feature count under the runtime cap

The all-camera RootSIFT path keeps the strongest responses up to the feature cap. Lowering the cap reduces comparisons and can remove weaker, less repeatable points. It also removes geometric coverage if too few strong responses remain. With patch refinement at 0.30 px and Huber at 1.0, the 400-feature trial improved both error metrics on seq05 and ran 13.85 s faster than the isolated 500-feature benchmark. On seq03 it ran faster with higher RMSE and peak error than the 500-feature profile.

The reduced schedule kept the within-frame stereo pairs, the same-camera temporal pairs, and cross-camera pairs at most two frames apart. A same-time stereo link sets the metric scale, so nearby same-camera matches can still extend a stereo point across time. Distant cross-camera pairs provide an additional route when one camera loses a point. Limiting them cut the 601-frame schedule from 63,793 to 34,595 pairs. On seq06 at the same 500-feature cap it cut the runtime from 82.23 s to 59.38 s and raised RMSE from 0.999400 to 1.005683 mm. All tested trajectories had full visual coverage. The full schedule was retained to preserve the better position and peak scores. [Mur-Artal and Tardós, 2017](https://arxiv.org/abs/1610.06475)

| Seq | Temporal pairing | Feature cap | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: | ---: |
| seq01 | Full | 400 | 1.596 | 5.880 | 59.88 |
| seq03 | Full | 400 | 1.084 | 6.040 | 61.01 |
| seq03 | Full | 600 | 1.072 | 6.120 | 84.27 |
| seq05 | Full | 400 | 1.139 | 2.567 | 63.54 |
| seq01 | Reduced | 700 | 1.600 | 5.838 | 62.58 |
| seq03 | Reduced | 700 | 1.068 | 6.033 | 65.26 |
| seq05 | Reduced | 700 | 1.141 | 2.615 | 61.95 |
| seq06 | Reduced | 500 | 1.005683 | 2.493 | 59.38 |

```sh
VT_FEATURES=400 VT_REFINE=1 VT_REFINE_SIGMA=0.30 VT_HUBER=1.0 VT_BA_CAUCHY=0 \
  make bench 5 OUT=data/submm-experiments/rootsift-400-continuation TRACK_FLAGS=
```

### Longer stereo tracks with patch refinement

The hybrid combination allowed tracks to extend to 48 frames and remeasured stereo disparity every five frames. Longer tracks constrain poses across a wider baseline, and repeated stereo matches limit growth of correlated errors from right-image temporal flow. Allowing a missing target right pixel preserved geometrically verified 3D-to-2D links when the right patch lacked a reliable match. The source still had stereo depth. Affine patch refinement used the projected geometry to initialize alignment to a common template. The final Cauchy pass limited the influence of large remaining reprojection residuals. [Shi and Tomasi, 1994](https://cecas.clemson.edu/~stb/klt/shi-tomasi-good-features-cvpr1994.pdf) [Mur-Artal and Tardós, 2017](https://arxiv.org/abs/1610.06475)

On seq03 this combination refreshed 17,798 stereo observations, used 38,739 verified keyframe matches without a target right pixel, and tracked all 601 poses in 22.57 s. The previous 500-feature RootSIFT run took 116.36 s with 1.056412 mm RMSE and a 5.935501 mm peak. The hybrid combination brought those errors to 1.046615 mm and 5.714480 mm. It raised both errors on seq01, to 1.604 mm RMSE and a 5.740 mm peak in 22.27 s. These comparisons test the combined profile.

```sh
VT_KLT_STEREO_REFRESH=1 VT_KLT_MAX_TRACK_AGE=48 VT_KLT_PNP_OPTIONAL_TARGET_STEREO=1 \
  VT_REFINE=1 VT_REFINE_SIGMA=0.45 VT_BA_CAUCHY=0.6 \
  make bench 3 OUT=data/submm-experiments/refresh-optional-patches-cauchy TRACK_FLAGS=--klt-rootsift
```

Tightening Cauchy to 0.4 slightly lowered seq03 RMSE to 1.046059 mm and increased its peak to 5.720908 mm in 22.12 s. A fresh release build reproduced the trajectory byte for byte in 21.04 s. Assigning the aligned patches a smaller 0.30 px standard deviation raised both metrics. Adding the keyframe cycle filter reduced the peak to 5.705 mm and raised RMSE to 1.067 mm. The 0.6 Cauchy profile took 21.50 s on seq05 and 23.70 s on seq07. It gave 1.159 mm RMSE with a 2.698 mm peak on seq05 and 1.343 mm RMSE with a 2.981 mm peak on seq07. Their respective 400-feature and stereo-revisit profiles gave lower errors.

Two more trials changed how frequently the right image measurement was reacquired from the left. Shortening the interval limits accumulated flow error and increases the number of direct stereo measurements. Lengthening it relies more on temporal evidence, which can preserve observations through changes in exposure or viewpoint. At two frames, seq03 scored 1.053 mm RMSE and a 5.618 mm peak in 22.18 s. At ten frames it scored 1.053 mm RMSE and a 5.691 mm peak in 21.79 s. A third trial kept the temporally tracked right pixel whenever stereo reacquisition failed, then applied the normal stereo validity check. It scored 1.057 mm RMSE and a 5.758 mm peak in 21.95 s. The selected code uses the five-frame interval with validated stereo reacquisition.

## Stereo anchor symmetry

The hybrid seeds KLT tracks and RootSIFT keyframe features in one camera. Starting from the other camera exposes different texture and occlusion boundaries and gives an independent choice of image correspondences. For the camera-swap experiment, both grayscale streams were reflected horizontally and their order was swapped. This keeps the disparity sign positive and changes the principal points to width minus one minus the original x coordinate. Angular rates were transformed as axial vectors. The fitted trajectory was then expressed at the original left optical center using the calibrated stereo baseline. Both passes processed all timestamps, and scoring used the original references. [Wang et al., 2017](https://openaccess.thecvf.com/content_ICCV_2017/papers/Wang_Stereo_DSO_Large-Scale_ICCV_2017_paper.pdf)

The equal-weight average used a rigid, fixed-scale alignment between estimates followed by position averaging and rotation interpolation. It used neither the orientation nor the position of the reference to align the two tracker outputs. Times include preparing the mirrored input and running both passes.

| Sequence | Left-anchor RMSE / peak (mm) | Right-anchor RMSE / peak (mm) | Average RMSE / peak (mm) | Between estimates RMSE (mm) | Wall time (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| seq01 | 1.517 / 5.609 | 1.591 / 5.922 | 1.533 / 5.656 | 0.514 | 38.99 |
| seq02 | 1.551 / 3.475 | 1.674 / 3.384 | 1.594 / 3.418 | 0.496 | 38.32 |
| seq03 | 1.046 / 5.721 | 1.052 / 5.902 | 1.044 / 5.811 | 0.190 | 42.77 |
| seq05 | 1.155 / 2.700 | 1.220 / 2.784 | 1.183 / 2.682 | 0.223 | 42.16 |
| seq08 | 1.698 / 5.709 | 1.666 / 5.658 | 1.676 / 5.683 | 0.295 | 46.99 |
| seq09 | 1.601 / 3.231 | 1.924 / 4.326 | 1.646 / 3.647 | 1.303 | 48.08 |

The seq03 anchor estimates differed by 0.190 mm RMSE with a maximum difference of 0.439 mm. Their common calibration and image data mean this is a sensitivity check on feature selection. The seq05 comparison uses the longer-track hybrid settings with Cauchy at 0.4. Its 400-feature RootSIFT profile still gives the lower benchmark errors.

The retained `VT_KLT_RIGHT_ANCHOR=1` option performs the reflection during video decoding. It converts poses and points back to the original left-camera frame and restores the original pixel coordinates, image labels, and order of the reported radial coefficients. The regular tracker reproduced the seq08 right-anchor score of 1.665883 mm RMSE and a 5.658264 mm peak directly from the original sensor files in 22.46 s, with all 602 poses visually tracked. The synthetic stereo-anchor test checks the position, rotation, point cloud, and image-coordinate transforms.

The native seq08 output agreed with the independently transformed prototype to 0.13 nm in camera position and below 0.0001 px across all 228,853 exported image measurements. With the right anchor and three supporting keyframe views, seq04 ran in 20.46 s at 1.543033 mm RMSE and a 3.928326 mm peak. The left-anchor cycle profile gives a smaller 3.441 mm peak. Right-anchor stereo revisits with the near-fixed disparity prior gave 1.109441 mm RMSE and a 2.690363 mm peak on seq07 in 32.11 s. The left-anchor revisit profile gave 1.171 mm and 2.705 mm.

Adding patch refinement to the seq07 right-anchor revisit profile gave 1.154 mm RMSE and a 2.679 mm peak in 22.28 s. Adding gamma 0.65 to the unrefined profile gave 1.142 mm RMSE and a 2.682 mm peak in 21.52 s. The unrefined right-anchor revisit profile gives the lower RMSE.

```sh
VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_PRIORS=30,30,30,30,1000000 \
  VT_REFINE=1 VT_REFINE_SIGMA=0.45 VT_BA_CAUCHY=0.6 \
  make bench 8 OUT=data/submm-experiments/right-anchor-native-radial \
  TRACK_FLAGS="--klt-rootsift --refine-radial-distortion"
```

```sh
VT_KLT_RIGHT_ANCHOR=1 VT_KLT_CYCLE_SUPPORT=3 \
  make bench 4 OUT=data/submm-experiments/right-anchor-native-cycles TRACK_FLAGS=--klt-rootsift
VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_PRIORS=30,30,30,30,1000000 \
  make bench 7 OUT=data/submm-experiments/right-anchor-native-revisit TRACK_FLAGS=--klt-rootsift
```

A joint-bundle replay tested whether sharing a single pose across both seq01 maps would help more than averaging the two outputs. It used the retained pixels exported by each run, reset measurement standard deviations to 0.75 px, and used the mean trajectory to initialize the solve. The distinct-landmark replay suppressed a secondary track when its stereo pixels were near the same primary track at three or more shared timestamps and across roughly 60% of its stereo observations. Suppression reduces double-counting of correlated image evidence. The left-only replay scored 1.522 mm RMSE and a 5.601 mm peak. It was followed by 1.560 mm and 5.727 mm with distinct secondary landmarks and 1.553 mm and 5.755 mm with all secondary landmarks. These are solver replays of previously filtered observations. [Triggs et al., 2000](https://hal.inria.fr/inria-00548290/document)

### Vertical residual weighting

Rectified stereo disparity is predominantly horizontal. For a point measured in both cameras, the two vertical observations can share localization error because one patch seeded the other. The trial reduced the secondary vertical weight by multiplying its assumed standard deviation by two. It applied the same scaling to the residual and its Jacobians in registration and bundle adjustment. The right-only observations still constrain both axes. A factor of twenty tested near omission of this coordinate, similar to the three-coordinate stereo observation used by ORB-SLAM2. [Mur-Artal and Tardós, 2017](https://arxiv.org/abs/1610.06475)

| Sequence | Secondary vertical sigma factor | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | 2 | 1.514 | 5.578 | 19.20 |
| seq02 | 2 | 1.544 | 3.526 | 19.11 |
| seq03 | 2 | 1.044 | 5.751 | 21.72 |
| seq03 | 20 | 1.054 | 5.793 | 23.33 |

The factor of two lowered RMSE by 0.003 mm on seq01, 0.006 mm on seq02, and 0.002 mm on seq03. It lowered the peak on seq01 and raised it on seq02 and seq03. Fresh seq01 and seq02 runs reproduced the trajectories byte for byte in 19.94 s and 19.95 s. In the right-anchor seq04 profile, the weighting lowered the peak from 3.928 to 3.857 mm and raised RMSE from 1.543 to 1.544 mm in a 19.62 s run. This weighting is opt-in.

```sh
VT_STEREO_SECONDARY_Y_SIGMA=2 VT_KLT_CYCLE_SUPPORT=3 \
  make bench 1 2 OUT=data/submm-experiments/stereo-y-sigma2-cycles TRACK_FLAGS=--klt-rootsift
```

### Leave-one-out disparity calibration

All nine recordings report the same camera serial number and stereo baseline. The trial used the median horizontal disparity correction from the other eight default runs to estimate a small rig-wide offset, without reading any reference pose. The median avoids letting one clip's geometry or lighting dominate the calibration. Each test copied its supplied calibration, added the offset to the right principal point, and strongly constrained the remaining disparity correction in bundle adjustment. The original video, IMU, and timestamp files were used directly.

| Sequence | Right principal-point offset (px) | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | +0.00795 | 1.561 | 5.572 | 31.79 |
| seq03 | +0.02520 | 1.091 | 5.672 | 25.90 |
| seq03 | 0.00000 | 1.113 | 5.586 | 24.72 |
| seq08 | +0.02520 | 1.693 | 5.669 | 24.40 |

The shared offset produced a small gain over the zero-offset control on seq03. The independently fitted disparity correction in the 1.046 mm profile gave lower RMSE there. On seq08, the right-anchor fit gave a lower RMSE and peak than the shared-offset trial. The worktree retains the supplied calibration files. [Scharstein et al., 2014](https://elib.dlr.de/90624/1/ScharsteinEtal2014.pdf)

### Luminance and subpixel interpolation

KLT uses image intensity to localize a patch. A camera response transform changes the contrast available to the detector and alignment, especially in dark regions. The fixed-power trial mapped normalized intensity to its 0.65 power in both cameras. Local contrast equalization used an 8-by-8 tile grid and a clip limit of 1.5. The fixed mapping treats corresponding pixels consistently across views. Local equalization can add dark features, and its spatially varying mapping changes how a feature looks as it moves across the frame. These are empirical intensity transforms. [Bergmann, Wang, and Cremers, 2018](https://arxiv.org/abs/1710.02081) [Sabry et al., 2022](https://doi.org/10.3390/s22228967)

| Sequence | Input transform | Position RMSE (mm) | Peak (mm) | Wall time including preparation (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Fixed power 0.65 | 1.556 | 5.775 | 26.12 |
| seq03 | Fixed power 0.65 | 1.029 | 5.658 | 28.01 |
| seq03 | Local equalization | 1.082 | 5.974 | 36.87 |
| seq08 | Local equalization | 1.666 | 5.753 | 46.00 |

The fixed-power trial improved both position metrics on seq03. On seq08, the right-anchor trial gave slightly lower RMSE and a lower peak than local equalization.

The retained `VT_LUMA_GAMMA` option applies the same fixed mapping as the tracker decodes each original grayscale stream. On seq03 it reproduced the staged 0.65-power trajectory byte for byte in 22.74 s. This profile scored 1.029472 mm RMSE and a 5.658119 mm peak with all 601 poses visually tracked.

```sh
VT_LUMA_GAMMA=0.65 VT_KLT_STEREO_REFRESH=1 VT_KLT_MAX_TRACK_AGE=48 \
  VT_KLT_PNP_OPTIONAL_TARGET_STEREO=1 VT_REFINE=1 VT_REFINE_SIGMA=0.45 VT_BA_CAUCHY=0.4 \
  make bench 3 OUT=data/submm-experiments/gamma-native-.65-refresh TRACK_FLAGS=--klt-rootsift
```

Changing the exponent to 0.50 gave 1.065 mm RMSE and a 5.814 mm peak in 22.16 s. Exponent 0.80 gave 1.049 mm RMSE and a 5.689 mm peak in 22.17 s. Adding `VT_STEREO_SECONDARY_Y_SIGMA=2` to the 0.65 profile gave 1.026665 mm RMSE and a 5.668976 mm peak in 22.14 s. On seq05, the 0.65 profile gave 1.174 mm RMSE and a 2.574 mm peak in 22.03 s. The 400-feature profile gives the lower seq05 RMSE and peak.

Moving the gamma-plus-weighted seq03 profile to the right anchor gave 1.061 mm RMSE and a 5.941 mm peak in 23.01 s. Doubling the gyro factor in the left-anchor profile tested whether tighter short-term rotation constraints could reduce the position-rotation ambiguity. It gave 1.027285 mm RMSE and a 5.679003 mm peak in 22.79 s. The selected profile uses the repository's default gyro factor.

A separate patch-alignment trial used separable Catmull–Rom bicubic interpolation for subpixel samples. A smoother interpolant can reduce pixel-phase-dependent localization bias. It needs a wider sampling border and more intensity evaluations. It scored 1.049 mm RMSE with a 5.689 mm peak on seq03 in 23.12 s and 1.705 mm RMSE with a 5.751 mm peak on seq08 in 23.97 s. The selected patch refinement uses the original bilinear interpolation. [Schreier, Braasch, and Sutton, 2000](https://ncorr.com/download/publications/schreierbspline.pdf)

Five seq03 trajectories from different camera anchors, luminance transforms, and residual weights had their position peak at frame 2. The peak magnitudes ranged from 5.658 to 5.974 mm. After independent fixed-scale alignment, all five frame-2 error vectors lay within 0.358 mm of their mean. Changes to the selected visual measurements therefore moved this peak much less than the residual itself.

### Seeding local tracks from both cameras

The shared-budget experiment divided the original 320 active-track slots between two corner detectors. Within-frame epipolar search and forward–backward KLT verified each seed across the stereo pair. A candidate from the second camera had to lie away from already occupied locations in both images. This tests whether the second camera's visibility and texture can improve local pose constraints within the same track budget. RootSIFT keyframes retained the original anchor for each run. [Shi and Tomasi, 1994](https://cecas.clemson.edu/~stb/klt/shi-tomasi-good-features-cvpr1994.pdf)

| Sequence | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: |
| seq01 | 1.611 | 6.159 | 21.54 |
| seq03 | 1.049 | 5.555 | 23.21 |
| seq07 | 1.150 | 2.694 | 23.62 |

The experiment lowered the seq03 peak by 0.114 mm against the gamma-plus-weighted control and increased its RMSE by 0.023 mm. It raised RMSE on all three sequences. The selected tracker seeds from one camera per run.

## Revisit density and match quality

The original revisit profile caches one stereo pair every ten frames. Each target can receive matches from three source frames. The denser trials sampled every two or every five frames and kept the minimum source-to-target separation at 40 video frames and the spacing between selected sources at 30 video frames. More frequent targets can add constraints to poses that otherwise depend on short optical-flow tracks. Comparisons in this section use the original fixed-scale position scorer and reference files. [Mur-Artal and Tardós, 2017](https://arxiv.org/abs/1610.06475)

| Sequence | Revisit stride (frames) | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | 2 | 1.630 | 6.434 | 18.54 |
| seq03 | 2 | 1.061 | 5.972 | 21.17 |
| seq03 | 5 | 1.052 | 5.771 | 23.18 |
| seq07 | 10 | 1.109 | 2.690 | 32.11 |
| seq07 | 2 | 1.086 | 2.486 | 20.33 |
| seq07 | 1 | 1.070 | 2.453 | 26.40 |
| seq08 | 10 | 1.666 | 5.658 | 22.46 |
| seq08 | 5 | 1.655 | 5.709 | 22.81 |
| seq08 | 2 | 1.624 | 5.814 | 20.46 |
| seq09 | 2 | 2.158 | 4.719 | 20.00 |

Seq07 gained 15,126 additional stereo observations at stride ten, 66,839 at stride two, and 131,151 at stride one. Increasing the density improved both its RMSE and peak. Seq08's denser schedules lowered RMSE and raised the peak. Adding dense revisits to the selected seq01, seq03, and seq09 settings raised both errors. The runtimes of these runs include decoding, registration, optimization, and export.

A second trial deferred all revisit matching until after bundle adjustment. A refined map should supply more accurate projection seeds and exclude some poor source tracks. The solver ran again after accepting matches. At stride two, seq01 scored 1.612 mm RMSE and a 6.255 mm peak in 22.21 s, seq03 scored 1.057 mm and 5.850 mm in 28.25 s, seq07 scored 1.104 mm and 2.536 mm in 30.44 s, and seq08 scored 1.674 mm and 5.929 mm in 31.80 s. The first two peaks were lower than the early dense results. The lower-RMSE seq07 and seq08 dense results came from matching against the initial map.

One prototype searched for a missing view when a landmark already had a pixel in one camera. It required the flowed pixel in the observed camera to agree with the existing pixel within 0.75 px, then kept the existing pixel and used the recovered one to complete the pair. This uses the existing correspondence as an independent check on the patch while adding a direct depth constraint. At 40-frame separation and an eight-match pair threshold it recovered zero observations on seq03 and seq07.

With a minimum separation of four frames and an eight-frame spacing between sources, the completion trial recovered 2,091 pixels on seq03. Each recovery passed the same stereo and existing-pixel checks. The run took 23.24 s and scored 1.034 mm RMSE with a 5.766 mm peak. Both errors exceeded the corresponding profile without completion.

A separate rig calibration check estimated a residual right-camera rotation from vertical differences in matched stereo observations. It fitted on eight recordings at a time and measured normalized row alignment on the ninth. The rows are extracted from the existing tracks. On seq03, the more flexible model with an additional vertical principal-point term reduced its held-out row RMS from 0.3305 to 0.3291 px. On seq07 it rose from 0.3493 to 0.3634 px. On seq08 it rose from 0.3470 to 0.3481 px. The inconsistent transfer gives little evidence for one fixed correction across the recordings, so the staged calibration was left as supplied.

### Source selection and disparity verification

The coverage trial considered the twelve nearest eligible source poses. For each, it projected previously unseen landmarks into the target stereo pair and scored their distribution on a 6-by-4 image grid, capping the contribution of each cell at eight. It discounted sources farther from the target pose. This favors image coverage while preserving the existing patch checks and the three-source budget. A separate trial required the measured target disparity to be within 0.9 px of the initial 3D prediction. The additional gate tests whether rejecting large depth discrepancies improves pose estimation. [Zhang and Vela, 2015](https://openaccess.thecvf.com/content_cvpr_2015/papers/Zhang_Good_Features_to_2015_CVPR_paper.pdf)

| Sequence | Trial at stride two | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq03 | Coverage and disparity gate | 1.067 | 6.008 | 23.83 |
| seq05 | Coverage and disparity gate | 1.162 | 2.549 | 23.22 |
| seq07 | Coverage | 1.094 | 2.563 | 23.13 |
| seq07 | Disparity gate | 1.087 | 2.490 | 23.11 |
| seq08 | Coverage | 1.599 | 5.694 | 23.93 |
| seq08 | Disparity gate | 1.628 | 5.820 | 23.66 |

Coverage lowered both errors on seq08 relative to ranking sources by pose alone at stride two. The stride-ten result still has the lower peak of 5.658 mm. Across the first two seconds of seq08, the unranked stride-two run lowered RMSE from 3.034 to 2.877 mm relative to stride ten. Its largest error was at frame 34 in both cases. At stride one, seq07's error at its peak frame 276 fell from 2.690 to 2.453 mm. Its RMSE also fell in both the first two seconds and the rest of the recording.

```sh
VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=1 \
  VT_PRIORS=30,30,30,30,1000000 make bench 7 \
  OUT=data/submm-experiments/dense-revisit-1-right TRACK_FLAGS=--klt-rootsift

VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=2 VT_KLT_REVISIT_COVERAGE=1 \
  VT_PRIORS=30,30,30,30,1000000 VT_REFINE=1 VT_REFINE_SIGMA=.45 VT_BA_CAUCHY=.6 \
  make bench 8 OUT=data/submm-experiments/revisit-coverage-radial \
  TRACK_FLAGS="--klt-rootsift --refine-radial-distortion"
```

### Tracking in both time directions

The time-reversal trial reversed both luma videos losslessly, reversed the timestamps, and negated the gyro rates. Each direction ran the same tracker and used only video, calibration, timestamps, and IMU inputs. The restored trajectories were rigidly aligned to each other at fixed scale, then their positions and rotations were averaged. Agreement between these estimates measures sensitivity to the temporal direction of the front end and the revisit schedule. The wall times include video preparation and both tracking passes.

| Sequence | Forward RMSE / peak (mm) | Backward RMSE / peak (mm) | Average RMSE / peak (mm) | Between estimates RMSE (mm) | Wall time (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| seq03 | 1.027 / 5.669 | 1.068 / 6.102 | 1.041 / 5.883 | 0.226 | 53.20 |
| seq07 | 1.086 / 2.486 | 1.147 / 2.620 | 1.108 / 2.550 | 0.289 | 54.59 |

The single forward pass gave lower benchmark errors on both sequences.

### Landmark weighting from stereo consistency

Individual image residuals can look small while their left–right difference repeatedly disagrees with the fitted landmark depth. A track-level weight uses that shared evidence across frames. After the initial robust fit, the trial computed each landmark's median absolute disparity residual in units of the combined pixel standard deviation. For tracks with at least four stereo observations and a median above 0.65, it multiplied the bundle weight by the squared ratio of the threshold to the median, with a floor of 0.15. The second fit then used those weights.

| Sequence | Tracks downweighted | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: |
| seq03 | 652 | 1.030 | 5.699 | 21.98 |
| seq05 | 267 | 1.139181 | 2.571386 | 61.93 |
| seq07 | 755 | 1.089 | 2.498 | 23.03 |

The weight change raised both errors on seq03 and seq07. On seq05, it lowered RMSE by 0.000168 mm and raised the peak by 0.004464 mm. The earlier seq05 profile gives the lower peak and uses the unmodified track weights.

### Separate target and source intervals

The selected setting visits every video frame as a target and uses every fifth frame as a source, which coincides with the existing RootSIFT keyframe interval. Denser targets add constraints across the sequence. Thinning the source frames gives less preference to clusters of nearly identical temporal patches and uses source frames that participate in keyframe matching. The camera pose, temporal spacing, image flow, and stereo geometry checks still apply.

| Sequence | Target interval | Source interval | Added stereo observations | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| seq07 | 1 | 5 | 186,819 | 1.057085 | 2.398544 | 28.69 |
| seq08 | 1 | 5 | 136,835 | 1.588117 | 5.620921 | 27.95 |

Allowing up to six sources per target gave 1.065604 mm RMSE with a 2.480742 mm peak on seq07 at stride one in 29.25 s. The three-source, five-frame source schedule lowered both errors. The six-source stride-two run on seq08 gave 1.641054 mm RMSE and a 5.833701 mm peak in 24.66 s. The selected tracker keeps the three-source limit and exposes the source and target sampling intervals.

Fresh release runs reproduced both selected trajectories byte for byte in 26.23 s on seq07 and 28.17 s on seq08. The seq07 run peaked at 5.01 GB of resident memory on the benchmark machine. The memory cost reflects the cached stereo KLT pyramids for every target. The coverage-ranked stride-two seq08 trial reproduced its trajectory byte for byte in 23.61 s. The default ten-frame seq07 revisit profile also reproduced its earlier trajectory byte for byte in 22.28 s. All 27 release tests passed.

```sh
VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=1 VT_KLT_REVISIT_SOURCE_STRIDE=5 \
  VT_PRIORS=30,30,30,30,1000000 make bench 7 \
  OUT=data/submm-experiments/revisit-keyframe-source-right TRACK_FLAGS=--klt-rootsift

VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=1 VT_KLT_REVISIT_SOURCE_STRIDE=5 \
  VT_PRIORS=30,30,30,30,1000000 VT_REFINE=1 VT_REFINE_SIGMA=.45 VT_BA_CAUCHY=.6 \
  make bench 8 OUT=data/submm-experiments/revisit-keyframe-source-radial \
  TRACK_FLAGS="--klt-rootsift --refine-radial-distortion"
```


### Patch alignment uncertainty and template selection

The existing affine alignment eliminates brightness gain and offset from the patch fit. After a successful alignment, the uncertainty trial estimates the remaining intensity variance from the squared photometric residual, with degrees of freedom for the six affine and two brightness parameters. It divides by the squared gain to express the noise in the template's intensity units. The translation block of the inverse regularized Hessian accounts for coupling between translation and affine deformation. The fitted warp moves this block into the measured image's pixel coordinates. The square root of half the covariance trace gives a scalar standard deviation for the existing bundle adjustment. The trial caps that component at 0.9 px and adds an independent 0.25 px uncertainty in quadrature to account for localization error outside the photometric model. Pixels that keep their original position also keep their original weights. [Baker and Matthews, 2004](https://doi.org/10.1023/B%3AVISI.0000011205.11775.FD) [Wong and Majji, 2017](https://openaccess.thecvf.com/content_cvpr_2017_workshops/w10/html/Wong_Uncertainty_Quantification_of_CVPR_2017_paper.html)

The template trial reads the median and quartile observations of a landmark track. It uses the trace of the inverse Hessian's translation block to favor patches with gradients that constrain motion along both axes. The selection cost grows with distance from the middle of the track to limit viewpoint change and allow either quartile to replace a weak middle template. [Shi and Tomasi, 1994](https://cecas.clemson.edu/~stb/klt/shi-tomasi-good-features-cvpr1994.pdf)

| Seq | Patch profile | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Weighted patch fit added to the cycle and vertical-weight profile | 1.536 | 5.907 | 18.08 |
| seq03 | Weighted patch fit | 1.034 | 5.712 | 28.01 |
| seq03 | Template selection | 1.047 | 5.756 | 18.97 |
| seq03 | Template selection and weighted patch fit | 1.055 | 5.758 | 19.42 |
| seq07 | Template selection and weighted patch fit added to the revisit profile | 1.105 | 2.509 | 25.21 |
| seq08 | Fixed-weight patches with the median template | 1.588 | 5.621 | 27.95 |
| seq08 | Weighted patch fit | 1.576 | 5.557 | 23.22 |
| seq08 | Template selection | 1.568 | 5.565 | 33.13 |
| seq08 | Template selection and weighted patch fit, 0.35 px floor | 1.563 | 5.524 | 27.44 |
| seq08 | Template selection and weighted patch fit, 0.25 px floor | 1.558299 | 5.476406 | 25.45 |
| seq08 | Template selection and weighted patch fit, 0.15 px floor | 1.558223 | 5.469969 | 28.72 |
| seq08 | Median template and fixed 0.25 px deviation | 1.574595 | 5.553810 | 27.81 |
| seq08 | Template selection and fixed 0.25 px deviation | 1.558383 | 5.478052 | 28.69–29.39 |
| seq08 | Template selection and fixed 0.15 px deviation | 1.562119 | 5.460549 | 30.13 |

Combining adaptive weighting at a 0.25 px floor with template selection lowered seq08 RMSE by 0.029818 mm and the peak by 0.144515 mm. Its largest residual remains at frame 34, and the peak after the first two seconds fell from 3.940 to 3.926 mm. A fresh release rerun reproduced the adaptive seq08 trajectory byte for byte in 23.33 s. The seq03 profile with fixed weights and the median template also reproduced its trajectory byte for byte. A synthetic patch check confirmed that greater intensity noise increased the trial's estimated localization uncertainty. Seq01 and seq07 scored higher than their selected profiles after adding patch refinement with the options shown. The three seq03 comparisons held the rest of its patch profile fixed and all raised both errors.

The adaptive weighting trial and the matched fixed 0.25 px trial differed by 0.000084 mm RMSE and 0.001646 mm at the peak. At the same fixed 0.25 px deviation, choosing the template reduced seq08 RMSE by 0.016212 mm and the peak by 0.075758 mm. The 0.15 px fixed profile lowered the peak by another 0.017503 mm and raised position RMSE by 0.003736 mm. The selected profile retains template selection with the existing fixed 0.25 px deviation. The release rerun reproduced all 602 poses byte for byte in 29.39 s. A separate seq06 rerun reproduced the sub-millimeter trajectory in 79.38 s. All 27 release tests passed.

```sh
VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=1 VT_KLT_REVISIT_SOURCE_STRIDE=5 \
  VT_PRIORS=30,30,30,30,1000000 VT_REFINE=1 VT_BA_CAUCHY=.6 \
  VT_REFINE_ANCHOR_QUALITY=1 VT_REFINE_SIGMA=.25 \
  make bench 8 OUT=data/submm-experiments/patch-template-fixed-release \
  TRACK_FLAGS="--klt-rootsift --refine-radial-distortion"
```


### Directional patch uncertainty

The translation covariance can represent a patch that constrains horizontal motion more tightly than vertical motion, or motion along one diagonal more tightly than the other. The directional trial used a separate variance per image axis in one variant and the full covariance in another. It added the same variance floor as the scalar profile, whitened the image residual and its Jacobians with the inverse Cholesky factor, and applied the existing outlier threshold in the whitened coordinates. The same correspondence and template selection rules were used in each paired comparison. [Wong and Majji, 2017](https://openaccess.thecvf.com/content_cvpr_2017_workshops/w10/html/Wong_Uncertainty_Quantification_of_CVPR_2017_paper.html)

| Seq | Covariance | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Full | 1.533 | 5.919 | 19.57 |
| seq03 | Full | 1.039 | 5.730 | 23.31 |
| seq07 | Full | 1.105 | 2.502 | 30.13 |
| seq08 | Diagonal | 1.559 | 5.481 | 28.60 |
| seq08 | Full | 1.559 | 5.485 | 27.83 |

The directional model gave a small peak reduction over the scalar patch trial on seq07. The unrefined revisit profile still had both a lower RMSE and a lower peak. Both directional models on seq08 raised the RMSE and peak of the scalar trial. The selected patch profile uses the scalar estimate.

### Landmarks from another recording

Seq06 shows the same room and mannequin as the other labeled recordings. The mapping pilot used the seq06 stereo reconstruction as a source of metric landmarks for seq01, seq03, seq07, and seq08. It associated SIFT detections within 1.5 px of an exported landmark observation on every 24th frame. Reciprocal RootSIFT matches had to pass a nearest-neighbor ratio test. A three-point RANSAC fit estimated a rigid map alignment with fixed scale. The pilot first held out a third of the source landmarks to check how well the alignment transferred, then used all the candidates for a final fit and retained one-to-one pairs within 7 mm. The landmark preparation and map alignment used only images and tracker outputs. Independent stereo observations can constrain depth when the same scene is captured from different viewpoints. [Campos et al., 2021](https://doi.org/10.1109/TRO.2021.3075644)

| Target | Held-out pairs within 9 mm | Median held-out 3D residual (mm) | Final pairs |
| --- | ---: | ---: | ---: |
| seq01 | 36 | 4.231 | 71 |
| seq03 | 35 | 3.108 | 70 |
| seq07 | 49 | 4.644 | 112 |
| seq08 | 11 | 6.653 | 22 |

A fixed-observation bundle replay added soft 3D priors for the final pairs. The control and all three prior strengths used the same exported pixels, initialized at the same poses and assigned a common 0.75 px measurement deviation. The 2, 4, and 8 mm prior deviations bracketed the measured map disagreement. These runs test the additional constraint on an existing reconstruction.

| Target | Control RMSE (mm) | Control peak (mm) | Prior deviation (mm) | Lowest prior RMSE (mm) | Peak at lowest prior RMSE (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| seq01 | 1.522479 | 5.584577 | 2 | 1.515809 | 5.675767 |
| seq03 | 1.023953 | 5.662213 | 4 | 1.017478 | 5.701181 |
| seq07 | 1.057554 | 2.402848 | 8 | 1.059576 | 2.405400 |
| seq08 | 1.575350 | 5.594963 | 2 | 1.565352 | 5.557285 |

The map priors raised the peaks on seq01 and seq03 and raised both errors on seq07. Seq08 gained 0.010 mm in RMSE in the replay, and its single-recording end-to-end profile scored 1.558 mm. The shared-map trial remains an offline experiment.

### Disparity transfer from temporal left-image rays

This diagnostic triangulated each landmark from a subset of its left-image observations and the recovered camera poses. It then predicted disparity at held-out frames using the supplied focal length and baseline. A spatial correction would be useful if rectification left a repeatable image-position-dependent horizontal residual. The check kept landmarks with measurable temporal parallax and required the held-out left reprojection to agree within 0.8 px before evaluating right disparity. It estimated a constant offset and a quadratic image-position correction on eight recordings at a time. The recovered poses carry stereo information from the original fit, so the disparity comparison is conditional on those poses. [Scharstein et al., 2014](https://elib.dlr.de/90624/1/ScharsteinEtal2014.pdf)

| Held-out recording | Held-out samples | Nominal disparity RMS (px) | Constant correction RMS (px) | Spatial correction RMS (px) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | 3,943 | 0.5988 | 0.5958 | 0.5976 |
| seq02 | 3,091 | 0.5906 | 0.5857 | 0.5844 |
| seq03 | 5,281 | 0.6071 | 0.6016 | 0.6002 |
| seq04 | 1,966 | 0.9855 | 0.9947 | 0.9894 |
| seq05 | 2,102 | 0.5199 | 0.5056 | 0.4940 |
| seq06 | 2,029 | 0.5311 | 0.5056 | 0.4966 |
| seq07 | 7,068 | 0.3939 | 0.4028 | 0.4027 |
| seq08 | 5,746 | 0.4536 | 0.4602 | 0.4547 |
| seq09 | 2,505 | 0.7280 | 0.7485 | 0.7380 |

The spatial correction improved the held-out disparity fit on five recordings and worsened it on four. Seq07, seq08, and seq09 had smaller RMS with the nominal calibration. This diagnostic supplies limited evidence for a common spatial correction across the recordings.

### Revisit profile transfer to seq02, seq04, and seq09

The right-anchor, every-frame revisit profile that improved seq07 used every fifth frame as a source and held the horizontal disparity correction near zero. Applying this combination to the following recordings tests whether dense cross-time evidence and a tighter calibration prior transfer to other motions on the same rig.

| Seq | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: |
| seq02 | 1.905 | 4.052 | 23.70 |
| seq04 | 1.638 | 3.579 | 24.13 |
| seq09 | 2.111 | 4.360 | 24.42 |

The transfer raised both errors on seq02 and seq09. On seq04 it lowered the peak from 3.928 to 3.579 mm and raised RMSE from 1.543 to 1.638 mm. The left-anchor correspondence-cycle profile reached the lowest measured seq04 peak of 3.441 mm with 1.648 mm RMSE.

### Stereo revisit agreement and source timing

A temporal KLT track in each camera gives two paths from a source stereo landmark to the target. The closure trial independently aligned the target anchor patch into the other target camera, initialized using that camera's temporal prediction. It compared the two positions in that image with a 0.55 px Euclidean gate. In the averaging trial, accepted measurements used the midpoint of the two other-camera positions and kept the anchor-camera position. The gate checks agreement across three image relationships. Averaging can reduce localization noise when the paths disagree slightly and share no large bias. A separate local-track trial checked the same agreement during periodic stereo refresh, while preserving the anchor measurement if the signals disagreed. [Geiger, Ziegler, and Stiller, 2011](https://www.cvlibs.net/publications/Geiger2011IV.pdf)

Revisit sources normally follow distance in pose space. The time-bracket trial keeps the best-ranked source and promotes the best-ranked source on the opposite side of the target timestamp, when available. It keeps the source count, time separation, pose limits, and image checks. Observations from both directions connect the target to different parts of the trajectory and can reduce dependence on temporally correlated tracks.

| Seq | Trial | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq03 | Local stereo refresh agreement at 0.45 px | 1.058 | 5.821 | 18.99 |
| seq03 | Local stereo refresh agreement at 0.75 px | 1.038 | 5.739 | 21.58 |
| seq07 | Near-pose sources with stereo agreement | 1.057 | 2.393 | 23.73 |
| seq07 | Near-pose sources with stereo agreement and averaging | 1.053 | 2.397 | 23.79 |
| seq07 | Time-bracketed sources | 1.049 | 2.393 | 23.19 |
| seq07 | Time-bracketed sources with stereo agreement and averaging | 1.042 | 2.389 | 26.12 |

The local gates rejected 2,947 and 1,224 refreshes on seq03 and raised both position metrics. On seq07, the combined profile verified 156,927 of 183,259 candidate revisit observations and accepted 156,913 after the per-pair support check. The preceding near-pose profile had 1.057085 mm RMSE and a 2.398544 mm peak. The combined profile gave 1.042007 mm RMSE and a 2.388617 mm peak. Release reruns reproduced that trajectory byte for byte in 26.41 s and 26.21 s. Applying bracketing and stereo agreement to the selected seq08 patch profile raised both metrics to 1.566 mm RMSE and a 5.518 mm peak in 27.56 s. With the two options disabled, the seq08 release rerun reproduced the selected trajectory byte for byte in 28.24 s. All 27 release tests passed.

```sh
VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=1 VT_KLT_REVISIT_SOURCE_STRIDE=5 \
  VT_PRIORS=30,30,30,30,1000000 VT_KLT_REVISIT_BRACKET=1 VT_KLT_REVISIT_CLOSURE=.55 \
  make bench 7 OUT=data/submm-experiments/revisit-closure-bracket-release TRACK_FLAGS=--klt-rootsift
```

### One-dimensional patch alignment for disparity

The rectified stereo trial kept the existing KLT match as an initial estimate and maximized zero-mean normalized cross-correlation over a 7-by-7 patch along the epipolar row. At each integer column interval, bilinear interpolation makes the centered right patch affine in horizontal shift. Normalized correlation can therefore be checked at the interval endpoints and its stationary point. The search used a 0.75 px radius and a minimum correlation of 0.86. The horizontal-only control sampled along the KLT-estimated row and used the same bounded optimization. Both variants kept the existing vertical measurement. The change tests whether constraining the photometric search to one axis removes a source of disparity bias. [Scharstein and Szeliski, 2002](https://doi.org/10.1023/A%3A1014573219977)

| Seq | Trial | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq03 | Patch search on the rectified row | 1.037 | 5.864 | 19.35 |
| seq03 | Patch search on the measured row | 1.034 | 5.823 | 20.59 |
| seq03 | 480 active KLT tracks with existing stereo matching | 1.033 | 5.754 | 19.72 |
| seq07 | Patch search on the rectified row | 1.063 | 2.372 | 28.10 |

The higher track budget tests whether more locally tracked landmarks improve pose conditioning without adding more RootSIFT keyframes. It yielded 225 more retained landmarks on seq03 and raised both errors. The epipolar patch trial lowered the seq07 peak and increased RMSE. Both patch variants and the higher track budget remain experimental.

### Overlapping landmark tracks

Dense revisits can give two landmark IDs observations of the same feature. The merge trial required at least three shared stereo timestamps spanning ten frames, 4D image separation within 0.95 px, 3D separation under 12 mm, and agreement in at least three quarters of shared stereo observations. A separate 1.5 px limit rejected a track union if either shared camera measurement disagreed substantially. The union kept one observation per camera per timestamp, averaged coincident positions, and used the larger of their original standard deviations. That avoids counting two estimates from the same pair of frames as independent evidence. Combining the tracks also lets nonoverlapping timestamps constrain one 3D point. [Triggs et al., 2000](https://hal.inria.fr/inria-00548290/document)

| Seq | Trial | Merged landmarks | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: | ---: |
| seq07 | Time-bracketed sources and merge | 175 | 1.050 | 2.392 | 32.55 |
| seq07 | Time-bracketed sources, stereo agreement, and merge | 182 | 1.040680 | 2.381597 | 27.54 |
| seq08 | Merge in the patch-template profile | 90 | 1.557796 | 5.515570 | 35.06 |

Merging changed seq07 RMSE by 0.001327 mm and peak error by 0.007020 mm in the better of its paired comparisons. On seq08 it raised the peak from 5.478 to 5.516 mm. The merge remains an experimental variant.

### Correlation between stereo pixel measurements

For a separate measurement check, near-duplicate stereo tracks were paired using repeated image and world-position agreement. Subtracting the coordinates of two observations at the same timestamp cancels the shared reprojection, and subtracting the median difference for a pair removes its static offset. On seq07, 7,715 differences from 250 track pairs had Pearson correlations of 0.527 between horizontal coordinates and 0.517 between vertical coordinates. On the patch-refined seq08 map, 4,543 differences from 139 pairs had correlations of 0.069 and 0.041. These differences measure disagreement between tracked feature estimates conditional on the association and filtering.

The bundle trial modeled noise across cameras separately for each axis. For standardized residuals `z_left` and `z_right` with correlation `rho`, the secondary residual becomes `(z_right - rho * z_left) / sqrt(1 - rho²)`. This is the inverse Cholesky transform for a paired Gaussian measurement. The trial applied the same linear transform to the projection derivatives and used the existing robust loss on the transformed coordinates. Monocular measurements used their existing residuals. The seq07 diagnostic motivated testing coefficients of 0.5. After adding the stereo agreement and averaging step, the measured correlations increased to 0.695 and 0.719 across 7,910 differences from 254 track pairs. The projection transform also applies to stereo pose refinement and the bundle outlier checks. [Wong and Majji, 2017](https://openaccess.thecvf.com/content_cvpr_2017_workshops/w10/html/Wong_Uncertainty_Quantification_of_CVPR_2017_paper.html)

| Seq | Correlated axes | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Horizontal and vertical | 1.547 | 5.557 | 20.06 |
| seq03 | Horizontal and vertical | 1.034 | 5.697 | 24.23 |
| seq07 | Horizontal and vertical | 1.145 | 2.510 | 30.56 |
| seq07 | Horizontal | 1.132 | 2.493 | 28.23 |
| seq07 | Vertical | 1.054 | 2.412 | 31.30 |

All covariance variants increased position RMSE. The seq07 results indicate that one coefficient per axis, applied to every stereo pair, does not capture the structure needed to improve the fit. The near-duplicate diagnostic samples a subset of tracking paths and includes their shared patch and association errors.

On seq03, lowering the initial Huber transition to 0.8 tested reducing the influence of large residuals before outlier filtering and the final Cauchy fit. It gave 1.027634 mm RMSE and a 5.668591 mm peak in 27.65 s. Fitting residual radial distortion tested for systematic image-position bias and yielded 1.033 mm RMSE and a 5.726 mm peak in 24.72 s. Both settings increased RMSE compared with the 1.026665 mm control.

### Independent motion near seq07's largest residuals

The earlier dense-revisit profile peaked at zero-based frame 276. The time-bracketed and stereo-agreement control peaked at frame 272. To check the neighborhood of the earlier peak, one two-frame pose fit triangulated features in the source stereo pair and tracked the anchor pixels to the target image. A second fit used the other camera as the anchor and converted the result to the original left optical center. Each fit used only the two timestamps, the rig calibration, and the images. Gyro integration used the visual timing offset of 0.25 ms. The table reports displacement norms, which are invariant to rigid changes of world frame.

| Frames | Stereo left anchor (mm) | Stereo right anchor (mm) | Revisit estimate (mm) | Reference (mm) |
| --- | ---: | ---: | ---: | ---: |
| 262–276 | 63.661 | 64.066 | 64.020 | 63.770 |
| 270–276 | 24.128 | 23.469 | 24.228 | 24.228 |
| 275–276 | 3.720 | 3.521 | 3.729 | 3.933 |
| 276–277 | 3.799 | 3.621 | 3.773 | 3.539 |
| 510–522 | 45.325 | 45.058 | 44.744 | 46.109 |
| 522–534 | 40.519 | 40.474 | 40.479 | 39.901 |

The 262–276 turn was 2.221° and 2.224° in the independent image fits, 2.230° in the gyro, and 2.342° in the reference. The adjacent-frame motions near frame 276 were within 0.42 mm of the reference with either anchor. At 510–522 both image fits put displacement between the global estimate and the reference. At the longer 276–296 baseline, the two independent fits diverged by 17.22 mm with 18 and 15 inliers, respectively. The local evidence supports checking intermediate-baseline motion on both views before using it to constrain the trajectory.

### Source interval and robust loss in the combined seq07 profile

With time bracketing and stereo agreement active, sampling sources every third frame gives the tracker more candidate viewpoints, while sampling every seventh frame spreads the candidate pool further in time. The target cadence, three-source limit, and minimum separation between chosen sources stayed fixed. A lower Cauchy scale separately tested stronger downweighting of large reprojection residuals in the final fit.

| Source interval (frames) | Final Cauchy scale | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| ---: | ---: | ---: | ---: | ---: |
| 3 | 0.8 | 1.051588 | 2.362091 | 24.81 |
| 5 | 0.8 | 1.042007 | 2.388617 | 26.41 |
| 7 | 0.8 | 1.072623 | 2.439798 | 24.42 |
| 5 | 0.5 | 1.049535 | 2.395216 | 28.49 |

The five-frame schedule with Cauchy scale 0.8 gives the lowest RMSE of these configurations. The three-frame schedule gives the lowest measured seq07 peak.

### Short-baseline metric stereo motion

The motion replay sampled every fifth video frame and fitted relative stereo motion over five, ten, and fifteen frames. It triangulated SIFT matches in the source stereo pair, initialized temporal KLT with the existing trajectory projection, and estimated pose from the tracked pixels with PnP-RANSAC. It repeated the fit in both time directions and from both camera anchors, converting each displacement to the original left-camera center. Each retained edge had at least three valid fits, with at least 25 inliers per fit and no more than 2 mm disagreement between displacement vectors. These are additional image measurements conditional on the existing trajectory used to seed the searches. [Badino, Yamamoto, and Kanade, 2013](https://openaccess.thecvf.com/content_iccv_workshops_2013/W07/papers/Badino_Visual_Odometry_by_2013_ICCV_paper.pdf)

The four-view variant tracked both camera images and jointly fitted the points and relative translation to both stereo pairs. It eliminated each point from the weighted linear system and iteratively reweighted the equations using inverse depth and a 0.5 px Huber transition. It separately tested rotations held at the visual fit and rotations integrated from the synchronized, bias-corrected gyro rates. Fitting all four images reduces reliance on depth from one stereo pair. The median dispersion among accepted visual fits fell from 0.457 to 0.198 mm on seq03 and from 0.480 to 0.256 mm on seq07. The passes took 21.43 and 23.16 seconds, respectively, including decoding and both rotation variants. [Triggs et al., 2000](https://hal.inria.fr/inria-00548290/document)

A sparse weighted translation replay balanced the relative displacements against the existing positions, with a robust 0.8 mm transition and optional second-difference regularization on the corrections. It interpolated corrections between the sampled frames while holding the original rotations and map fixed. The table gives the lowest RMSE in each sweep. Runtimes for the extra PnP measurements were 17.84–21.47 s on seq01, seq03, seq07, and seq08. The additional seq02 extraction took 35.82 s while another benchmark was running.

| Seq | Measurement | Accepted edges | Control RMSE / peak (mm) | Lowest replay RMSE / corresponding peak (mm) |
| --- | --- | ---: | ---: | ---: |
| seq01 | PnP with source-pair depth | 303 | 1.514218 / 5.577631 | 1.452342 / 5.738981 |
| seq02 | PnP with source-pair depth | 330 | 1.544334 / 3.526102 | 1.537037 / 3.587756 |
| seq03 | PnP with source-pair depth | 315 | 1.026665 / 5.668976 | 1.026745 / 5.682333 |
| seq07 | PnP with source-pair depth | 339 | 1.042007 / 2.388617 | 1.040629 / 2.376951 |
| seq08 | PnP with source-pair depth | 354 | 1.558383 / 5.478052 | 1.558818 / 5.485130 |
| seq03 | Joint stereo, visual rotation | 347 | 1.026665 / 5.668976 | 1.025443 / 5.678214 |
| seq03 | Joint stereo, gyro rotation | 346 | 1.026665 / 5.668976 | 1.031139 / 5.693871 |
| seq07 | Joint stereo, visual rotation | 355 | 1.042007 / 2.388617 | 1.042177 / 2.379115 |
| seq07 | Joint stereo, gyro rotation | 355 | 1.042007 / 2.388617 | 1.041738 / 2.381515 |

The largest RMSE reduction was on seq01, with a 0.161 mm higher peak. Seq03's original graph differed from the independent five-frame displacements by a median of 0.148 mm. The corresponding figures were 0.179 mm on seq07 and 0.240 mm on seq01. Joint fitting improved the agreement of local estimates substantially, while changes in reference position scores stayed small on seq03 and seq07. For the 287 accepted seq02 pairs with at least 10 mm of motion, the local displacement projected onto the global displacement had a median scale ratio of 1.00177, with an interquartile range of 0.99610–1.00649. The diagnostic reference-to-estimate scale fit for the same global output was 0.99096. The two-frame measurements give little evidence for a uniform scale reduction.

### Image position and stereo measurement confidence

The stereo observations showed higher median vertical row disagreement near the principal point than farther out. The diagnostic restricted the measurements to surviving two-camera observations, with radius normalized by the farthest image corner in calibrated coordinates.

| Seq | Median row difference, radius 0–0.25 (px) | Median row difference, radius 0.50–0.75 (px) |
| --- | ---: | ---: |
| seq01 | 0.267 | 0.178 |
| seq02 | 0.306 | 0.197 |
| seq03 | 0.346 | 0.233 |
| seq07 | 0.242 | 0.178 |
| seq08 | 0.258 | 0.234 |
| seq09 | 0.256 | 0.211 |

The spatial weighting experiment multiplied the bundle's pixel standard deviation by `1 + amount * (1 - radius)²`. It tests whether the measured row scatter is a useful proxy for image localization uncertainty in the central scene. A vertical-only variant applied the multiplier to the vertical coordinate and scaled the corresponding derivatives, leaving horizontal disparity with its original confidence. Both variants used the supplied calibration and the same image matches before bundle adjustment. [Wong and Majji, 2017](https://openaccess.thecvf.com/content_cvpr_2017_workshops/w10/html/Wong_Uncertainty_Quantification_of_CVPR_2017_paper.html)

| Seq | Confidence variant | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Both axes, amount .65 | 1.544 | 5.585 | 17.42 |
| seq02 | Both axes, amount .35 | 1.531597 | 3.519987 | 19.07–24.03 |
| seq02 | Both axes, amount .65 | 1.529 | 3.556 | 17.16 |
| seq02 | Both axes, amount 1.15 | 1.531 | 3.574 | 23.96 |
| seq02 | Vertical only, amount .65 | 1.519792 | 3.536896 | 21.27 |
| seq03 | Both axes, amount .65 | 1.026 | 5.696 | 24.90 |
| seq03 | Both axes, amount 1.15 | 1.027 | 5.705 | 23.07 |
| seq03 | Vertical only, amount .65 | 1.027 | 5.705 | 30.79 |
| seq07 | Both axes, amount .65 | 1.043 | 2.364 | 23.96 |
| seq07 | Vertical only, amount .65 | 1.053 | 2.395 | 38.71 |
| seq09 | Both axes, amount .65 | 1.685 | 3.486 | 18.07 |

The mild isotropic weighting improved both seq02 metrics. Vertical-only weighting reached a lower RMSE with a slightly higher peak. Applying the same changes to seq03 gave little RMSE benefit and raised the peak.

A third trial attenuated the **difference** between the two vertical residuals while preserving the common row direction in standardized coordinates. The common component contains most of the vertical pose information in a rectified pair. The difference is more directly sensitive to stereo misalignment and uncertain patch correspondence. The trial used the same center taper and included the configured secondary-camera vertical weight in the common and difference directions.

| Seq | Confidence variant | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq02 | Vertical only, amount 1.15 | 1.508 | 3.536 | 20.03 |
| seq02 | Vertical difference only, amount .65 | 1.548 | 3.532 | 19.92 |
| seq03 | Vertical difference only, amount .65 | 1.029 | 5.693 | 23.80 |
| seq07 | Vertical difference only, amount .65 | 1.043 | 2.392 | 27.06 |

The differential variant raised both errors on all three recordings. The simple isotropic profile at .35 gives seq02 a measured reduction in both metrics. The vertical-only and differential implementations remain prototypes.

### Local luminance contrast and exposure

A robust affine regression on tracked patch intensities found median predicted consecutive-frame changes of 0.413 gray levels in the first two seconds of seq03 and 0.332 afterward. Seq07 measured 0.282 and 0.246. The largest predicted changes on seq03 occurred later and reached about 5 gray levels. These measurements characterize whole-frame gain and offset over patches that survived matching. Local changes from lighting and reflections can still affect patch alignment. [Haussecker and Fleet, 2001](https://www.cs.toronto.edu/~fleet/research/Papers/ieeePAMI2001.pdf)

The decoder trial computed a mean and variance over a 15-by-15 neighborhood for each pixel and blended the normalized signal into the original luma. It added a variance floor of 144 gray levels squared before normalization to keep nearly flat patches from amplifying noise. The normalized signal was centered at 128 and scaled by 32. The blend preserves larger image structures while making local patch contrast less sensitive to gain and offset. [Lee and Yoon, 2016](https://bmva-archive.org.uk/bmvc/2016/papers/paper083/paper083.pdf)

| Seq | Contrast variant | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Blend .50 | 1.628 | 5.994 | 23.18 |
| seq02 | Blend .25 | 1.479821 | 3.688903 | 19.96–30.46 |
| seq02 | Blend .25 with symmetric vertical weights | 1.592 | 3.850 | 24.04 |
| seq02 | Blend .50 | 1.524 | 3.549 | 19.11 |
| seq02 | Blend .80 | 1.611 | 3.491 | 22.86 |
| seq02 | Blend .50 plus isotropic center weighting .65 | 1.527 | 3.561 | 23.95 |
| seq03 | Blend .50 | 1.046 | 5.818 | 22.30 |
| seq07 | Blend .50 | 1.067 | 2.499 | 27.22 |
| seq09 | Blend .50 | 1.895 | 4.199 | 21.36 |

The 0.25 mix yielded the largest seq02 RMSE gain and raised the peak at the same timestamp, 800381.209 ms. The 0.80 mix lowered the peak and raised RMSE above the seq02 control. Adding central weighting to the 0.50 blend raised both errors relative to that blend alone. Restoring equal vertical weights with the 0.25 blend raised both errors. This tests whether the luminance change could replace the existing secondary-camera vertical weighting.

On seq02, separate stereo-only fits from the two cameras measured 2.371–2.559 mm of displacement into the peak frame and 2.401–2.435 mm out of it. The reference gave 2.342 and 2.558 mm, respectively. From frame 297 to 303, the image fits gave 13.185–13.252 mm and the reference gave 13.165 mm. Those short-interval displacement norms agree much more closely than the globally aligned position at frame 297.

The retained optional contrast blend supplies the lowest measured seq02 RMSE. The mild center weighting supplies a separate profile that improves both RMS and peak relative to the preceding profile. The release build reproduced all 600 seq02 poses byte for byte for both profiles in 19.96 s and 19.07 s, respectively. With both options disabled, the release build reproduced the seq03 control byte for byte in 22.45 s. All 27 release tests passed.

```sh
VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 VT_LUMA_LOCAL_BLEND=.25 \
  make bench 2 OUT=data/submm-experiments/local-contrast-final-seq02 TRACK_FLAGS=--klt-rootsift

VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 VT_BA_CENTER_SIGMA=.35 \
  make bench 2 OUT=data/submm-experiments/center-uncertainty-final-seq02 TRACK_FLAGS=--klt-rootsift
```

### Pixel phase across recordings

A period-one-pixel sinusoid tested for transferable sampling bias after fitting a low-frequency calibration model to projected landmarks. The diagnostic fitted nuisance calibration terms on two thirds of landmarks, trained phase coefficients on eight recordings, and evaluated the correction on held-out landmarks in the ninth. The transferred sine/cosine amplitudes were below 0.003 px, and held-out RMS changed by at most about 0.0001 px. The projection and observations came from the same bundle fits, so this check characterizes residual phase structure conditional on those fits. This provided little support for adding a common pixel phase correction.

### Brightness compensation in KLT matches

The normalized translation trial refined accepted forward-backward KLT matches in 7-by-7 patches. It projected out brightness offset and gain from the patch gradients before solving the two-coordinate translation update. Corrections were capped at 0.55 px and kept only when the normalized correlation reached 0.92. It tested direct stereo, local temporal tracks, and long revisits separately. This targets brightness changes between the two patches being matched. [Baker, Gross, and Matthews, 2003](https://publications.ri.cmu.edu/storage/publications/pub_files/pub4/baker_simon_2003_2/baker_simon_2003_2.pdf)

| Seq | KLT trial | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq03 | Normalized translation for stereo matches | 1.038 | 5.677 | 18.97 |
| seq03 | Normalized translation for local temporal tracks | 1.095 | 5.886 | 19.07 |
| seq03 | Normalized translation for all match paths | 1.106 | 6.017 | 18.87 |
| seq07 | Normalized translation for temporal revisits | 1.041 | 2.388 | 31.55 |
| seq07 | Normalized translation for all match paths | 1.114 | 2.427 | 44.04 |
| seq03 | 11-by-11 KLT window | 1.074 | 5.783 | 31.22 |
| seq07 | 11-by-11 KLT window | 1.060 | 2.405 | 31.06 |
| seq03 | 21-by-21 KLT window | 1.090 | 6.103 | 23.01 |
| seq07 | 21-by-21 KLT window | 1.147 | 2.541 | 28.20 |

The smaller window tests whether narrowing the patch reduces interference from depth discontinuities and neighboring surfaces. The larger window tests whether more surrounding pixels better constrain weak texture. Both window sizes raised RMSE and peak error on both sequences. All normalized-translation settings raised both metrics on seq03. Seq07 had a small gain when only temporal revisits used the normalized translation fit. The retained KLT window is 15 by 15.

### Long-baseline four-view stereo checks

The long-baseline replay extended the four-view fit to revisit candidates separated by at least 50 frames. Candidate pairs came from nearby reconstructed poses within 0.14 m and 0.18 rad. The fitter held the relative visual rotation, optimized translation and point depths across both stereo pairs, and compared results from both camera anchors and time directions. It retained at least three supported fits within 2 mm of one another. The nearby-pose criterion limits changes in image appearance while admitting large temporal separation. [Mur-Artal and Tardós, 2017](https://arxiv.org/abs/1610.06475)

| Seq | Retained pairs | Median separation (frames) | Median displacement difference from global estimate (mm) | Lowest replay RMSE / peak (mm) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | 94 | 97.5 | 0.762 | 1.516383 / 5.600270 |
| seq03 | 154 | 177.5 | 0.481 | 1.030624 / 5.666412 |
| seq07 | 179 | 195 | 0.260 | 1.042396 / 2.375495 |

Each replay held rotations and map geometry fixed. The lowest-RMSE loop settings still raised RMSE on all three recordings. Extraction took 27.33–34.74 s while the KLT ablations were running. The loops provide an independent check on metric translation conditional on the existing poses used for matching and rotation.

### Error concentration and reference timing

With the same rigid alignment held fixed, omitting only the largest seq03 residual would give 1.001117 mm RMS on the remaining frames. Its largest error, 5.669 mm at zero-based frame 2, accounts for 5.07% of squared position error. The first second contributes 24.67%. These are diagnostics of error concentration. The benchmark scores all 601 frames.

Separate short-baseline fits from the two cameras observed 1.871–1.983 mm of motion from frame 0 to 1, where the first two reference poses are identical. From frame 1 to 2 the image fits measured 2.092–2.113 mm, compared with 4.775 mm in the reference. Between frames 39 and 40 they measured 1.304–1.463 mm and 0.167°–0.177°, while gyro integration measured 0.164°. The reference reports 4.682 mm and 1.202° for the same interval.

A diagnostic shift scan interpolated the estimated positions over a common interior window and fitted a fixed-scale rigid alignment at each test offset. On seq03 the first two seconds favored a shift of −10.34 ms, while the rest favored +2.22 ms. Over the full interior window, a single offset reduced RMS by about 0.003 mm. Seq08 also favored opposite signs in the early and later windows. The source timestamps and the original scoring alignment govern every benchmark result above.

### Stereo confidence from image agreement

The row-based confidence trial multiplied the secondary-camera pixel standard deviation by `hypot(1, row_disagreement / scale)` on observations with both camera pixels. Row disagreement is measured in secondary-camera pixels using the calibrated rectified row mapping. This is a soft weight on both coordinates because a vertically inconsistent correspondence can also carry uncertain horizontal disparity. The branch preserves match coverage and leaves its coordinate values available to the existing bundle adjustment. [Scharstein and Szeliski, 2002](https://doi.org/10.1023/A%3A1014573219977)

The held-out disparity check removed smooth calibration terms fitted on two thirds of the landmarks and stratified the remaining landmarks by row disagreement. For seq03, the median absolute horizontal disparity residual rose from 0.222 px to 0.362 px between the 0–0.25 and 0.75–1.00 px row bins. The 90th percentile rose from 0.798 to 1.262 px. The same 90th-percentile comparison rose from 0.531 to 1.123 px on seq07 and from 0.760 to 1.470 px on seq05. These statistics are conditional on the recovered map and surviving observations.

A photometric alternative compared the original matched stereo patches by zero-mean normalized correlation. It sampled 7-by-7 patches bilinearly at the match coordinates and increased the secondary-camera variance by the factor `1 + weight * (1 - max(0, correlation)^2)`. The squared positive correlation is the variance explained by a positive-gain affine brightness fit. The setting leaves the match coordinates intact and uses the original variance for near-flat patches or patches that cross the image boundary. A separate gyro trial increased the rotation weight from 825 to 3300, testing whether greater trust in the synchronized gyroscope reduces the rotation–translation ambiguity.

| Seq | Change from its selected control | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Row confidence, 0.35 px scale | 1.528 | 5.595 | 19.70 |
| seq03 | Row confidence, 0.35 px scale | 1.023900 | 5.616195 | 21.70 |
| seq03 | Row confidence, 0.65 px scale | 1.026235 | 5.662437 | 25.59 |
| seq05 | Row confidence, 0.35 px scale | 1.143 | 2.562 | 63.55 |
| seq07 | Row confidence, 0.35 px scale | 1.040645 | 2.373536 | 27.49 |
| seq07 | Row confidence, 0.15 px scale | 1.035640 | 2.366541 | 63.01 during concurrent trials |
| seq01 | Photometric patch confidence | 1.521 | 5.590 | 20.64 |
| seq03 | Photometric patch confidence | 1.031 | 5.671 | 24.16 |
| seq07 | Photometric patch confidence | 1.039 | 2.389 | 29.23 |
| seq07 | Row confidence, 0.35 px, and photometric patch confidence, weight 8 | 1.035578 | 2.375254 | 29.35 |
| seq07 | Row confidence, 0.15 px, and photometric patch confidence, weight 8 | 1.025387 | 2.357321 | 30.40 |
| seq03 | Gyro weight 3300 | 1.029 | 5.691 | 22.90 |
| seq07 | Gyro weight 3300 | 1.041 | 2.378 | 30.44 |

The seq03 replay saved the tracked pixels, patch refinement, poses, and landmarks before bundle adjustment. Running the 0.35 px control on the saved observations reproduced its end-to-end score at the precision shown. Smaller row scales reduce confidence more quickly with disagreement. The sweep ran both weaker and stronger final Cauchy losses because the row multiplier changes the distribution of standardized reprojection residuals that reach the robust loss.

| Row scale (px) | Final Cauchy scale | Position RMSE (mm) | Peak (mm) |
| ---: | ---: | ---: | ---: |
| 0.45 | 0.4 | 1.024807 | 5.629318 |
| 0.35 | 0.4 | 1.023900 | 5.616195 |
| 0.25 | 0.4 | 1.022945 | 5.599580 |
| 0.20 | 0.4 | 1.021486 | 5.586154 |
| 0.15 | 0.4 | 1.019722 | 5.565245 |
| 0.10 | 0.4 | 1.018782 | 5.540592 |
| 0.075 | 0.4 | 1.018573 | 5.532899 |
| 0.05 | 0.4 | 1.019428 | 5.537300 |
| 0.025 | 0.4 | 1.022341 | 5.545071 |
| 0.35 | 0.3 | 1.027400 | 5.649714 |
| 0.35 | 0.55 | 1.021595 | 5.576143 |
| 0.15 | 0.55 | 1.016863 | 5.515869 |
| 0.10 | 0.55 | 1.016151 | 5.492568 |
| 0.075 | 0.55 | 1.016444 | 5.492645 |
| 0.10 | 0.7 | 1.015683 | 5.470188 |
| 0.075 | 0.7 | 1.016373 | 5.472429 |
| 0.15 | 0.7 | 1.016211 | 5.488539 |

These replay values measure the effect of weighting the same observations. Replay time measures only the bundle pass, and some trials shared the machine with a tracker or build. End-to-end times below include video decoding and correspondence search.

The saved seq03 graph contained 103,988 stereo observations with median row disagreement of 0.252 px. A 0.10 px scale gave a median secondary-camera inverse-variance multiplier of 0.136 and a mean of 0.283. The first second's median row disagreement was 0.241 px, close to 0.253 px in the rest of the sequence. The weight uses each match's quality throughout the recording.

To separate the effect of matching confidence from the overall weight of the secondary camera, a replay assigned every stereo match the same inverse-variance multiplier of 0.283 or 0.136. Both uniform settings scored worse than the variable weighting. A separate check distributed row-based uncertainty between both cameras because the disagreement depends on two measured coordinates. It multiplied each camera's standard deviation by a power of the same row factor, with both exponents set to 0.5 in the symmetric fit. A capped variant gave the secondary camera at least 5% of its original inverse variance.

| Seq03 fixed-observation variant | Position RMSE (mm) | Peak (mm) |
| --- | ---: | ---: |
| Uniform secondary multiplier 0.283 | 1.029697 | 5.552088 |
| Uniform secondary multiplier 0.136 | 1.034059 | 5.476705 |
| Row multiplier capped at 5% inverse variance | 1.017383 | 5.475588 |
| Row factor with primary exponent 0.15 and secondary exponent 1 | 1.009288 | 5.450644 |
| Row factor with symmetric exponents of 0.5 | 1.005421 | 5.501579 |
| Row factor with symmetric exponents of 0.5 and 0.15 px scale | 1.010332 | 5.528130 |
| Row factor with symmetric exponents of 0.5 and 0.075 px scale | 1.002033 | 5.484050 |
| Row factor with symmetric exponents of 0.5 and 0.05 px scale | 0.999172 | 5.457819 |
| Row factor with symmetric exponents of 0.25 | 1.017292 | 5.575898 |
| Row factor with symmetric exponents of 0.75 | 0.995595 | 5.462353 |
| Row factor with primary exponent 0.3 and secondary exponent 0.8 | 1.004846 | 5.442375 |
| Row factor with primary exponent 0.5 and secondary exponent 0.75 | 0.999684 | 5.444468 |
| Row factor with primary exponent 0.5 and secondary exponent 1 | 0.996594 | 5.432825 |

The exponent sweep uses 0.10 px unless indicated. The symmetric mode in the release code applies the square root of the row factor to each camera's standard deviation. For two equally precise cameras, this shares the influence of the observed discrepancy across their residuals. The calibration still predicts the row alignment, and scoring uses the original full reference.

| Seq | End-to-end release configuration | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq03 | Row confidence 0.075 px, Cauchy scale 0.7 | 1.016373 | 5.472429 | 23.51 |
| seq03 | Row confidence 0.10 px, Cauchy scale 0.55 | 1.016151 | 5.492568 | 22.94 |
| seq03 | Row confidence 0.075 px, Cauchy scale 0.7, and photometric weight 8 | 1.020648 | 5.516484 | 22.15 |
| seq03 | Row confidence 0.10 px, Cauchy scale 0.7 | 1.015683 | 5.470188 | 22.14 |
| seq03 | Symmetric row confidence 0.05 px and Cauchy scale 0.7 | 0.999172 | 5.457820 | 21.12 |
| seq03 | Symmetric row confidence 0.025 px and Cauchy scale 0.7 | 0.999169 | 5.422825 | 21.77–22.01 |
| seq03 | Symmetric row confidence 0.0125 px and Cauchy scale 0.7 | 1.002806 | 5.401443 | 22.42 |
| seq07 | Row confidence 0.15 px and photometric weight 8 | 1.025387 | 2.357321 | 28.76–30.40 |
| seq07 | Row confidence 0.075 px and photometric weight 8 | 1.003510 | 2.333538 | 28.80 |
| seq07 | Row confidence 0.05 px and photometric weight 8 | 0.985632 | 2.311942 | 30.54 |
| seq07 | Row confidence 0.05 px and photometric weight 16 | 0.976466 | 2.306351 | 30.11 |
| seq07 | Row confidence 0.025 px and photometric weight 8 | 0.954191 | 2.283860 | 31.37 |
| seq07 | Row confidence 0.0125 px and photometric weight 8 | 0.931008 | 2.258359 | 29.77–31.03 |

The seq03 secondary-only profile at 0.10 px lowered the peak by 0.199 mm and scored all 601 poses. Its peak remained at zero-based frame 2. With each trajectory's fixed-scale rigid alignment held constant, RMSE over the first 30 frames fell from 2.282 mm to 2.149 mm. RMSE over the remaining 571 rose from 0.914 mm to 0.918 mm. The 0.05 px and 0.025 px symmetric profiles both lowered the full RMSE below 1 mm. The selected 0.025 px profile lowered the peak at frame 2 by 0.246 mm and reproduced its trajectory byte for byte. The stronger 0.0125 px setting reduced the peak further and raised the full RMSE above 1 mm. The release runs at 0.15 px and 0.0125 px on seq07 reproduced their earlier trajectories byte for byte. With both confidence settings unset, seq02 reproduced the existing local-contrast trajectory byte for byte in 22.66 s. All 28 release tests passed, including the checks of secondary-row projection with different vertical intrinsics, symmetric weighting, and single-camera observations.

```sh
VT_LUMA_GAMMA=.65 VT_STEREO_SECONDARY_Y_SIGMA=2 VT_KLT_STEREO_REFRESH=1 \
  VT_KLT_MAX_TRACK_AGE=48 VT_KLT_PNP_OPTIONAL_TARGET_STEREO=1 VT_REFINE=1 VT_REFINE_SIGMA=.45 \
  VT_BA_CAUCHY=.7 VT_BA_STEREO_ROW_SIGMA=.025 VT_BA_STEREO_ROW_SYMMETRIC=1 \
  make bench 3 OUT=data/submm-experiments/row-confidence-symmetric-.025-final-seq03 TRACK_FLAGS=--klt-rootsift

VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=1 VT_KLT_REVISIT_SOURCE_STRIDE=5 \
  VT_KLT_REVISIT_BRACKET=1 VT_KLT_REVISIT_CLOSURE=.55 VT_PRIORS=30,30,30,30,1000000 \
  VT_BA_STEREO_ROW_SIGMA=.0125 VT_KLT_STEREO_PHOTOMETRIC_WEIGHT=8 \
  make bench 7 OUT=data/submm-experiments/joint-stereo-confidence-.0125-seq07 TRACK_FLAGS=--klt-rootsift
```

The transfer used symmetric row confidence in three other selected profiles. Seq01 and seq05 had slightly lower peaks and higher RMSE. Seq08 had a higher RMSE and peak. These comparisons explain why the settings remain opt-in and why those three controls remain selected.

| Seq | Symmetric row scale (px) | Control RMSE / peak (mm) | Transfer RMSE / peak (mm) | Transfer time (s) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | 0.15 | 1.514218 / 5.577631 | 1.559796 / 5.553466 | 20.10 |
| seq05 | 0.10 | 1.139349 / 2.566922 | 1.156959 / 2.555441 | 61.08 |
| seq08 | 0.10 | 1.558383 / 5.478052 | 1.559593 / 5.515169 | 29.74 |

### Error concentration in the remaining recordings

The squared error fractions below use the fixed-scale alignment over every original reference timestamp. They show how much each recording could benefit from reducing its opening errors and how much residual error lies elsewhere. The profiles are the controls used before transferring symmetric row confidence.

| Seq | Zero-based peak frame | First second share of squared error | Last two seconds share of squared error | Position RMSE after first second (mm) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | 1 | 20.20% | 11.34% | 1.387747 |
| seq02 | 297 | 2.42% | 10.53% | 1.501135 |
| seq04 | 31 | 10.76% | 15.78% | 1.495416 |
| seq05 | 0 | 18.63% | 6.31% | 1.054359 |
| seq08 | 34 | 13.92% | 21.96% | 1.483322 |
| seq09 | 593 | 2.15% | 8.33% | 1.626062 |

The RMSE outside the opening second still exceeds 1 mm in each recording. The benchmark continues to include every frame.

### Seq05 calibration and confidence transfer

The held-out spatial disparity check on seq05 reduced horizontal RMS from 0.5199 px to 0.4940 px. The end-to-end trial therefore enabled the existing residual radial fit on the 400-feature RootSIFT patch profile. A radial term tests whether the expected image location of a point changes systematically with distance from the principal point. The run saved its observations before bundle adjustment so the same data could test final Cauchy losses, with a near-fixed disparity offset as a separate calibration control.

| Configuration | Position RMSE (mm) | Peak (mm) | Time (s) |
| --- | ---: | ---: | ---: |
| 400-feature control | 1.139349 | 2.566922 | 63.54 |
| Residual radial fit, end to end | 1.143620 | 2.553740 | 61.23 |
| Radial fit with final Cauchy scale 0.40, replay | 1.147438 | 2.585197 | 9.13 |
| Radial fit with final Cauchy scale 0.70, replay | 1.144009 | 2.567353 | 8.48 |
| Radial fit with final Cauchy scale 0.70 and near-fixed disparity, replay | 1.153115 | 2.560269 | 8.65 |
| Full seq03 symmetric confidence profile, end to end | 1.221434 | 2.648493 | 20.99 |
| Full seq07 row and patch confidence profile, end to end | 1.187053 | 2.606371 | 24.21 |

The radial fit lowered the peak by 0.013 mm and raised RMSE by 0.004 mm compared with the 400-feature control. The replay times cover only bundle adjustment. Transferring the two passing hybrid profiles tested whether the same correspondence weighting would work in a different recording. Both increased RMSE and peak on seq05. The four-view experiment below starts from the original 400-feature profile.

### Seq05 patch and observation quality

The saved 400-feature graph reproduced the nominal seq05 profile at 1.139349 mm RMSE and 2.566922 mm peak when fit with the original pinhole model. It contained 216,309 image measurements. The affine check refined 111,992 and kept the original feature coordinates for the other 104,317. A 7-by-7 patch reduces the chance of crossing a depth or texture boundary. A 15-by-15 patch uses more gradients to constrain translation and affine deformation. Both kept the same feature detection, matching, bundle loss, and pixel standard deviation for successful refinements.

| End-to-end patch setting | Refined image measurements | Position RMSE (mm) | Peak (mm) | Time (s) |
| --- | ---: | ---: | ---: | ---: |
| 11-by-11 control | 111,992 | 1.139349 | 2.566922 | 63.54 |
| 7 by 7 | 79,701 | 1.157730 | 2.529076 | 72.27 |
| 15 by 15 | 116,553 | 1.145500 | 2.561840 | 74.10 |
| 11 by 11 with conditioned template selection | 111,302 | 1.145560 | 2.583660 | 110.02 |

Template selection compares the middle and quartile patches by estimated translation variance and favors the more precise template. Profiling the patch variants overlapped with fixed-observation trials and release builds. The table gives observed end-to-end times under that load.

Snapshot trials changed the confidence of refined measurements while keeping their coordinates. The separate camera trials test whether the nominal 0.30 px uncertainty fits each camera equally well. Temporal weighting approximates the loss of independent information from nearby observations of one landmark. One variant gives each neighboring same-side view within the stated radius a coefficient of 0.35. The tapered variant weights a neighbor at separation `d` by `max(0, 1-d/radius)`. In both, the sum including the current view multiplies the measurement variance. The longer-track variant favors landmarks with at least five stereo timestamps across 45 frames or more by multiplying their standard deviations by 0.8.

| Fixed-observation setting | Position RMSE (mm) | Peak (mm) |
| --- | ---: | ---: |
| Refined sigma 0.18 px | 1.140994 | 2.595492 |
| Refined sigma 0.45 px | 1.146397 | 2.593851 |
| Refined sigma 0.60 px | 1.157926 | 2.637596 |
| Refined left sigma 0.18 px | 1.138290 | 2.580509 |
| Refined right sigma 0.18 px | 1.143730 | 2.603264 |
| Neighbor count over 2 frames | 1.144261 | 2.608422 |
| Neighbor count over 5 frames | 1.157907 | 2.637872 |
| Taper over 5 frames | 1.159718 | 2.601402 |
| Taper over 10 frames | 1.185156 | 2.605692 |
| More weight for longer tracks | 1.139741 | 2.562976 |
| Final Cauchy scale 0.70 with the nominal projection | 1.140212 | 2.578510 |
| Final Cauchy scale 0.40 with the nominal projection | 1.143159 | 2.597917 |
| Stiffer focal-length prior | 1.141881 | 2.599012 |
| Stiffer principal-point prior | 1.145289 | 2.556834 |
| Near-fixed intrinsics and stereo offsets | 1.151890 | 2.557339 |
| Gyroscope weight 0 | 1.139021 | 2.583775 |
| Gyroscope weight 3300 | 1.137584 | 2.561524 |

Larger calibration priors test whether small image-fit corrections compensate for noise in the matches. The gyroscope trials test whether changing the orientation constraint removes translation error coupled to a weak visual rotation estimate. The measured changes were small. The default rotation weight is 825.

The depth-boundary check looked for projections within 9 px from a different landmark at least 25% farther away or 20% nearer. It tagged 2,801 of 47,682 stereo measurements using the initial map. The median nominal horizontal disparity residual was 0.823 px near a boundary and 0.394 px elsewhere. Nearby observations across depth layers are vulnerable to changes in occlusion and view-dependent image appearance. The replay increased variance by up to four times according to image distance from one such neighboring point. It compared detecting closer occluders, detecting either depth direction, and averaging the weight over each landmark's track.

| Depth-boundary weighting, replay | Position RMSE (mm) | Peak (mm) |
| --- | ---: | ---: |
| Nearby closer point | 1.140071 | 2.585901 |
| Nearby closer or farther point | 1.139767 | 2.620831 |
| Landmark-average boundary likelihood | 1.140014 | 2.607078 |

Two-camera fits near the baseline's largest errors used the nearest timestamps and the corresponding four raw images. From frame 0 to 15, the two independent fits measured 17.071 mm and 17.030 mm. The tracker measured 16.995 mm and the reference 16.967 mm. Around the interior peak, the fits measured 20.087–20.417 mm from frame 270 to 276 and 22.724–22.738 mm from frame 276 to 282. The corresponding tracker distances were 20.157 mm and 22.688 mm. The reference distances were 19.258 mm and 23.501 mm. These comparisons concern displacement over each interval. The benchmark continues to score absolute position over the complete recording.

### Seq05 plane constraints

Fitting planes on two-thirds of the reconstructed landmarks found three broad surfaces with 162, 138, and 90 nearby held-out points. The corresponding surface normals fitted separately to the held-out points differed by 0.036°, 0.075°, and 0.060°. The held-out orthogonal RMS ranged from 1.54 to 1.73 mm among points within 3 mm of the fitted plane. These statistics are conditional on proximity to the plane and the existing stereo map.

The optimization trial extracted several planes after its ordinary bundle fit. It used a 4 mm membership gate, required enough points to span two directions, and admitted only landmarks with at least four surviving timestamped observations. Two planes passed those checks, with 382 and 200 landmarks. The trial added a squared perpendicular distance to the bundle objective. This constrains poorly determined stereo depth along a known surface normal. The refit variant alternates between optimizing the camera and point geometry and re-estimating planes on the same members. Allowing the planes to move reduces dependence on their initial fits. [Szeliski and Torr, 1998](https://www.microsoft.com/en-us/research/publication/geometrically-constrained-structure-from-motion-points-on-planes-2/)

| Plane configuration, replay | Position RMSE (mm) | Peak (mm) |
| --- | ---: | ---: |
| Fixed, 2 mm standard deviation | 1.139071 | 2.562513 |
| Refit, 2 mm standard deviation | 1.139203 | 2.560369 |
| Refit, 0.8 mm standard deviation | 1.137937 | 2.566411 |

The plane factor gave at most 0.0014 mm less RMSE and required another bundle pass. The plane code remains a replay prototype.

### Seq05 feature distribution and track links

The grid trial detected up to three times the feature budget and selected up to five keypoints per cell in an 8-by-5 image grid before filling the remaining 400-feature budget by detector response. Spatial coverage can reduce coupling between translation and rotation when high-contrast points cluster in one part of the image. The local-contrast trial used the existing 25% luma blend to strengthen texture while keeping the ordinary feature budget. The distant-link trial lowered the priority of 38,474 verified edges over 15 frames that shared matches in fewer than three other timestamps. Three-view checks test whether a descriptor match extends consistently before it influences landmark identity.

| Seq05 front-end setting | Position RMSE (mm) | Peak (mm) | End-to-end time (s) |
| --- | ---: | ---: | ---: |
| Spatially spread RootSIFT features | 1.127829 | 2.579280 | 114.94 |
| Local luminance contrast blend | 1.140912 | 2.580006 | 112.55 |
| Lower priority for unsupported distant edges | 1.166967 | 4.343494 | 65.96 |

The grid and contrast trials shared the machine with offline experiments. The grid reduced RMSE at a slightly higher peak. The unmodified feature detector and matching graph are used in the selected profile. A separate attempt at stricter bundle convergence reached the 120 s cap in replay. It tested whether additional optimization iterations could remove numerical error left by the usual stopping criterion.

### Seq05 four-view translation refinement

The wrapper runs the existing 400-feature stereo tracker first. It then samples every fifth stereo pair and checks relative translation across gaps of 5, 10, 15, and 20 frames. Each local fit starts with two-camera SIFT correspondences and uses forward–backward Lucas–Kanade checks in both cameras to find the same points at the second timestamp. The base rotation is fixed. Using both stereo pairs in one fit reduces dependence on depth triangulated from just one pair. The known stereo baseline sets the scale. Each fit eliminates the landmark coordinates from a weighted linear system and iterates depth weighting and pixel-residual outlier weighting. [Triggs et al., 2000](https://hal.inria.fr/inria-00548290/document)

Each interval needs agreement from at least three of four combinations of anchor camera and time direction. The largest difference between their metric displacements can be at most 2 mm. This produced 433 edges, including 88 at 20 frames. The median largest difference was 0.258 mm. The final sparse solve fits small translation corrections against these edges. It uses feature count, cross-check agreement, and a clamped inverse-square reprojection weight. A Huber transition of 1.4 mm limits the influence of larger displacement residuals. Relative to the penalty for departing from the base positions, the edge strength is 96 and the second-difference penalty is 16. The second differences keep corrections smooth in time, and linear interpolation applies them at the original timestamps. A uniform translation retains the first tracked camera's origin and keeps the corrected positions in the original bundle map's coordinate frame.

Under three source-frame folds with the same settings, held-out displacement RMS fell from 0.349 to 0.252 mm, from 0.337 to 0.256 mm, and from 0.363 to 0.273 mm. The folds share some images and use the original visual rotations, so this measures internal displacement agreement. Only the benchmark scorer compares the trajectory with the reference. The settings were selected using experimental benchmarks on seq05.

| Displacement experiment | Position RMSE (mm) | Peak (mm) |
| --- | ---: | ---: |
| Original 400-feature control | 1.139349 | 2.566922 |
| 5–15 frame fits, moderate edge strength | 1.069791 | 2.460211 |
| 5–15 frame fits, stronger weight and smoothing | 1.003787 | 2.508439 |
| Long revisit loops only, best replay RMSE | 1.111499 | 2.535803 |
| Local and long revisit edges, best replay RMSE | 1.082556 | 2.673051 |
| 5–40 frame fits, best reported replay RMSE | 1.012986 | 2.486675 |
| Selected 5–20 frame fits with reprojection confidence, end to end | 0.991984 | 2.419658 |

The end-to-end pilot used 86.10 s, of which 24.41 s went to the four-view stage. The standalone wrapper reproduced the score in 83.20 s and then in 83.11 s with the first-camera origin preserved. The final run retained all 602 original timestamps and rotations, with zero gap-filled poses. The position peak fell by 0.147 mm. The largest remaining error occurs at timestamp 945031.466 ms. All 28 release tests passed.

Run the following in a Python environment with OpenCV, NumPy, and SciPy available to `python3`.

```sh
make build
VT_FEATURES=400 VT_REFINE=1 VT_REFINE_SIGMA=.30 VT_HUBER=1.0 VT_BA_CAUCHY=0 \
  OPENBLAS_NUM_THREADS=1 TRACK=scripts/track-stereo-motion.py \
  scripts/bench.sh data/submm-experiments/seq05-stereo-motion-final data/dataset_extracted seq05
```

### Transfer to seq02, seq04, and seq09

The transfer held the seq05 displacement and smoothing parameters fixed. It extracted new edges from each recording using the previously selected trajectory for rotations and search initialization. The replay times include stereo image decoding, correspondence search, and translation correction. The base reconstruction ran separately.

| Seq | Verified edges | Control RMSE / peak (mm) | Transfer RMSE / peak (mm) | Refinement time (s) |
| --- | ---: | ---: | ---: | ---: |
| seq02 | 455 | 1.479821 / 3.688903 | 1.900804 / 4.268009 | 23.89 |
| seq04 | 338 | 1.543033 / 3.928326 | 1.737077 / 4.000566 | 23.61 |
| seq09 | 352 | 1.600986 / 3.231412 | 1.547621 / 3.190722 | 25.08 |

The local fits condition on the base rotations and share some images. Agreement between them supports combining translations on seq05 and seq09 under these profiles. Seq02 and seq04 scored better with their existing profiles. The fresh end-to-end seq09 run confirmed 1.547621 mm RMSE and a 3.190722 mm peak in 47.64 s, with all 602 poses visually tracked. The base tracker used 22.30 s of that run.

```sh
OPENBLAS_NUM_THREADS=1 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  scripts/bench.sh data/submm-experiments/seq09-stereo-motion-final data/dataset_extracted seq09
```

### Joint four-view pose refinement

The translation-only stage holds the relative rotation of each stereo pair fixed. An orientation error displaces the projection of a landmark by an amount that depends on its range and bearing, so translation can partially compensate for that error. The joint experiment adds the three rotation derivatives to the local fit and eliminates the point increments from the linearized problem. It initializes each fit with the base poses and uses the same verified image tracks and calibrated stereo baseline. At least three of the four combinations of camera anchor and time direction must agree in both position and rotation. A separate sparse solve fits smooth corrections to the full trajectory. It includes the derivative of the world-space displacement with respect to the source orientation. The first tracked camera defines the world frame, and the wrapper preserves the original timestamps. [Triggs et al., 2000](https://hal.inria.fr/inria-00548290/document)

The local replay sampled every fifth timestamp and compared gaps of 5–10 or 5–20 frames. It tested a fit with free rotation and a fit that penalizes rotation drift from the base by 500 pixels per radian. The stricter agreement gate was 1 mm and 0.07° and the wider gate was 2 mm and 0.10°. A revisit replay also searched for similar positions and viewing directions at least 45 frames apart. This gives the pose graph longer constraints on accumulated drift. Each anchor nominates at most two eligible partners. The final solve uses robust weights, a penalty for departing from the base poses, and second differences of the pose corrections to limit rapid changes. With the local profile the second-difference weight is 64. With revisits it is 4 so that constraints over a wider range can drive the solution.

| Sequence and control | Lowest local or combined replay RMSE (mm) | Peak at that RMSE (mm) |
| --- | ---: | ---: |
| seq01, original selected control | 1.480717 | 5.976660 |
| seq02, local contrast control | 1.475366 | 3.734122 |
| seq04, right-anchor control | 1.524327 | 3.673223 |
| seq04, right-anchor with local contrast, selected joint profile | 1.489646 | 3.541551 |
| seq08, patch-refined revisit control | 1.560741 | 5.484783 |
| seq09, original hybrid control with local and revisit edges, selected joint profile | 1.480959 | 3.090395 |

The lowest-RMSE replays on seq01 and seq02 also increased peak error. Seq08 scored higher in both metrics. The selected seq04 fit couples the 25% contrast blend to the stricter agreement gate and the rotation prior. The selected seq09 fit uses the wider gate and the free-rotation fits, including revisit pairs.

On seq04, joint fitting without a contrast change reached 1.524327 mm RMSE and a 3.673223 mm peak in 36.03 s. Adding the contrast blend and using the stricter local profile reached 1.489646 mm RMSE and a 3.541551 mm peak in 65.43 s in the end-to-end pilot. The release wrapper reproduced both position scores in 46.50 s, using 262 verified edges. A synthetic metric stereo test recovered a known rotation and translation from the four views with numerical error below `1e-10`.

On seq09, the raw-video pilot using local and revisit pose edges reached 1.480959 mm RMSE and a 3.090395 mm peak in 86.94 s while the bundle replays were also running. The release wrapper reproduced both scores in 50.74 s with 430 verified edges. Both release runs visually tracked all 602 timestamps. With the joint option unset, the final wrapper reproduced the selected seq05 trajectory byte for byte in 81.60 s.

The verified edges were also split into three held-out groups by source frame. Held-out displacement RMS on seq04 fell from 0.345–0.397 mm to 0.265–0.347 mm across the three folds. On seq09 it fell from 0.751–0.816 mm to 0.546–0.577 mm. Held-out orientation RMS fell in all six folds. The folds share some images and use the same base poses to initialize image matching. Against synchronized gyro rotations over five-frame intervals, RMS went from 0.0579° to 0.0575° on seq04 and from 0.0346° to 0.0312° on seq09.

```sh
make build
OPENBLAS_NUM_THREADS=1 VT_STEREO_JOINT_POSE=local VT_KLT_RIGHT_ANCHOR=1 VT_KLT_CYCLE_SUPPORT=3 \
  VT_LUMA_LOCAL_BLEND=.25 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  scripts/bench.sh data/submm-experiments/seq04-joint-stereo-final data/dataset_extracted seq04
OPENBLAS_NUM_THREADS=1 VT_STEREO_JOINT_POSE=revisit TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  scripts/bench.sh data/submm-experiments/seq09-joint-stereo-final data/dataset_extracted seq09
```

### Confidence transfer and stereo exposure timing

The raw-video trials applied existing measurement confidence and contrast settings to the selected controls. Stronger row confidence reduces the influence of disparities whose pixels disagree vertically. The contrast blend increases weak gradients before feature extraction. Seq09 tested row weighting together with patch confidence before applying any displacement refinement.

| Raw trial | Position RMSE (mm) | Peak (mm) | Time (s) |
| --- | ---: | ---: | ---: |
| seq01, secondary row scale 0.05 px | 1.536467 | 5.616599 | 23.50 |
| seq02, secondary row scale 0.05 px | 1.641254 | 3.978831 | 34.90 |
| seq04, local contrast blend 0.25 | 1.504766 | 3.771110 | 40.68 |
| seq08, secondary row scale 0.025 px | 1.568870 | 5.582746 | 50.11 |
| seq09, secondary row scale 0.05 px and photometric weight 8 | 1.735065 | 3.730328 | 38.01 |

Some of these runs shared the machine with solver replays. The contrast transfer improved both seq04 metrics, and the row-confidence transfers raised them. To test stereo exposure alignment independently, the timing diagnostic regressed vertical mismatch against observed vertical pixel velocity on tracks with stereo measurements in three consecutive frames. It first removed a low-order spatial and disparity-dependent rectification field. Held-out landmark and contiguous time folds compared the static field, a common delay, and a row-dependent delay.

The fitted common delays for seq01, seq02, seq04, seq08, and seq09 were +0.004, −0.148, −0.058, +0.034, and −0.129 ms. In the time folds, adding delay reduced vertical mismatch RMS by at most 0.00013 px. The row-dependent term had similarly small changes with both signs. These measurements support keeping the as-recorded stereo pairs. The benchmark still scores at the original timestamps.

### Split landmark checks and scene directions

The landmark replay triangulated a static point independently from each camera's temporal rays, or from the first and second halves of its track. Each fit predicted reprojections in the disjoint group. Propagated ray uncertainty and observed pixel variance normalized the cross-prediction errors. The test increased standard deviations on inconsistent tracks, testing whether a confident but incorrect association can pull the camera and the whole point track together. It used the original pre-bundle geometry and weights and kept every input pixel.

| Snapshot confidence test | seq02 RMSE / peak (mm) | seq04 RMSE / peak (mm) | seq08 RMSE / peak (mm) |
| --- | ---: | ---: | ---: |
| Camera split | 1.488 / 3.699 | 1.510 / 3.763 | 1.563 / 5.515 |
| Temporal split | 1.481 / 3.692 | 1.490 / 3.709 | 1.578 / 5.598 |
| Stronger weight from the worse split | 1.486 / 3.697 | 1.502 / 3.738 | 1.594 / 5.645 |

The temporal split improved the seq04 contrast control. The end-to-end joint pose profile reduced its peak further. The source retains the original bundle weights.

The scene-direction trial extracted long image lines, fitted vertical and horizontal directions from training frames using average inertial gravity to initialize the vertical, and predicted line normals at held-out frames. This tests orientation with image geometry that can remain observable when textured point tracks are sparse. Seq04 had 2,285 vertical and 1,612 horizontal line assignments. Its best position replay reached 1.523 mm RMSE and a 3.658 mm peak from the original right-anchor control. Held-out line residuals fell by roughly 0.00010 in normalized coordinates. The selected contrast plus joint pose profile scores lower, and the scene-direction code remains a diagnostic.

The shape diagnostic compared local and revisit displacements with and without an affine correction inferred only from the sensor estimates. For seq02 it reduced even-group held-out displacement RMS from 0.631 to 0.513 mm and increased position RMSE to 1.936 mm. For seq08, the corresponding figures were 0.491 to 0.411 mm and 1.843 mm. The two estimates share images and the base rotations, so these figures describe internal agreement. The standard scorer retains its fixed metric scale. A separate diagnostic applied a ten-frame Gaussian standard deviation to the fixed-scale position residuals. The low-pass residual retained 71–85% of the original squared error across the five remaining labeled sequences.

### Local contrast and camera-center checks

The follow-up varied the existing local contrast blend while holding the tracked camera, verification, and bundle settings fixed within each sequence. Local normalization reduces sensitivity to exposure changes and gives dark texture more weight in the patch gradients. Mixing in the original luma limits the change to features that already track well. [Bergmann, Wang, and Cremers, 2018](https://arxiv.org/abs/1710.02081)

| Seq | Contrast blend | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: |
| seq01 | 0.125 | 1.552964 | 5.741685 | 18.85 |
| seq02 | 0.125 | 1.635075 | 3.783591 | 19.41 |
| seq02 | 0.35 | 1.463150 | 3.538947 | 18.87 |
| seq08 | 0.15 | 1.563924 | 5.467396 | 25.88 |

The 0.35 mix improves both seq02 metrics relative to the 0.25 control. That setting is used for the map resection runs. The 0.15 seq08 mix trades 0.005541 mm more RMSE for a 0.010656 mm lower peak.

A rigid, body-fixed camera offset produces a world position change that varies with orientation. To check whether an origin convention explains the benchmarks, a diagnostic added each calibrated lever arm and reran the fixed-scale rigid alignment. For seq02 the left camera gave 1.480 mm RMSE, the stereo midpoint 2.251 mm, the IMU 2.787 mm, and the right camera 3.612 mm. A free lever arm fitted on two thirds of its trajectory and tested on the held-out third varied from about −0.3 to 13.2 mm on the x axis across folds. The first held-out window rose from 1.430 to 2.240 mm. Seq08's calibrated alternatives raised RMSE, although they lowered the peak. Every reported benchmark uses the original left-camera poses and supplied timestamps.

### Fixed-map stereo pose refinement

The wrapper now offers a pose-only fit against the sparse map produced by the native stereo bundle. Holding the 3D points fixed reduces the update to six camera parameters per frame. The solver uses up to five damped iterations and downweights projection errors outside the profile's Huber transition. The `observed` profile uses the bundle's exported pixels. The `persistent` profile keeps only landmarks observed at least eight times across at least 15 frames, so a short track carries less influence over a pose that will be used beyond that track. The fitted corrections are temporally filtered and anchored at the first visually tracked frame. [Triggs et al., 2000](https://thoth.inrialpes.fr/people/triggs/pubs/Triggs-hdr-papers.pdf)

The Huber transition is 0.7 px for seq01 and 0.3 px for the persistent and reobserved profiles. The latter two scale the right vertical residual by 0.5 and 0.75 respectively, giving more weight to horizontal measurements that constrain stereo depth and accommodating the measured row disagreement. Gaussian smoothing acts on the corrections alone, with a standard deviation of four frames for seq01 and eight for seq04 and seq09. The projection uses the supplied baseline, the bundle's disparity and radial estimates, and the mirroring convention of the right-anchor run.

The `reobserved` profile uses image measurements from farther-apart views of the same landmarks. Every fifth frame, it selects up to five geometrically nearby source views with temporal spacing. It starts a fresh KLT solve in each camera at the projected landmark position, checks temporal forward–backward agreement, and checks that tracking directly between the target cameras agrees within 0.64 px. When source views yield more than one estimate for a landmark, the estimates must agree before averaging. The pose solve uses observations transferred across at least 20 frames. This can add a measurement where a short track ended or avoid relying on the same incremental alignment through image noise and occlusions. [Shi and Tomasi, 1994](https://cecas.clemson.edu/~stb/klt/shi-tomasi-good-features-cvpr1994.pdf)

| Seq | Passed image measurements | Sampled frames | Prior RMSE / peak (mm) | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| seq01 | 232,036 | 601 | 1.514218 / 5.577631 | 1.474725 | 5.431544 | 28.65 |
| seq02 | 47,538 | 120 | 1.463150 / 3.538947 | 1.357889 | 3.112369 | 57.51 |
| seq04 | 179,057 | 602 | 1.489646 / 3.541551 | 1.374365 | 3.410674 | 75.67 |
| seq09 | 160,644 | 602 | 1.480959 / 3.090395 | 1.405722 | 2.907758 | 82.36 |
| seq02 with fitted image centers | 47,538 | 120 | 1.357889 / 3.112369 | 1.336817 | 2.790011 | 50.15 |

The local solve improved disjoint-landmark reprojection RMS on every fifth frame in an image-only check. Fitting two thirds of the landmarks and scoring the remaining third reduced seq02 reobserved RMS from 0.872 to 0.689 px. Seq08 also improved from 0.761 to 0.553 px under the same check, but its lowest-RMSE trajectory replay raised the peak. The holdout conditions on a map already estimated using the original image observations. It measures cross-landmark consistency and is separate from benchmark position accuracy. A synthetic test recovered a known pose to within `1e-8` in translation and rotation-matrix norm, and kept translation error below 0.1 mm after one 25 px measurement outlier.

Two follow-ups decoupled fresh match density from subsequent optimization. Applying local contrast to the new patch matches gave more observations on seq02 and a higher 1.373401 mm RMSE and 3.163808 mm peak. Sampling every third target frame gave a higher best RMSE of 1.394156 mm. A bundle replay inserted verified observations where the converged map lacked them or averaged them with agreeing originals. On seq02, the matched bundle replay scored 1.473039 mm RMSE with a 3.548384 mm peak, versus 1.500516 / 3.538503 mm for insertion and 1.498800 / 3.535866 mm for blending. The replay reconstructed the observation weights from the exported data. It controls for those weights by applying the same approximation in all three fits.

Three seq08 raw runs tested whether the large peak is sensitive to camera anchor or image-coordinate weighting. Raising the central uncertainty accounts for the larger row scatter measured near the principal point. Scaling the secondary camera's vertical standard deviation tests the relative influence of the two image axes. The opposite anchor tests the same weighting with a different set of seeded tracks.

| Seq08 profile | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | ---: | ---: | ---: |
| Retained right-anchor revisit, patch, and radial profile | 1.558383 | 5.478052 | 28.24 |
| Central pixel standard deviation multiplier 1.35 at the principal point | 1.557536 | 5.479739 | 29.05 |
| Right anchor, secondary vertical sigma factor 1.5 | 1.579105 | 5.542938 | 30.88 |
| Left anchor, secondary vertical sigma factor 1.5 | 1.588214 | 5.474340 | 67.59 |

All four tracked and matched all 602 timestamps. The central weighting changed both scores by less than 0.002 mm. The left-anchor trial reduced the peak by 0.004 mm at an RMSE cost of 0.030 mm. The original seq08 profile remains selected.

Seq01 and seq09 had sparser reobservations than seq02 and use the original exported pixels. Seq04 and seq09 use the fixed-map fit after joint four-view refinement.

With the map option unset, the seq05 wrapper reproduced its prior trajectory byte for byte in 104.84 s while a seq08 trial was running. It matched all 602 timestamps at 0.991984 mm RMSE and a 2.419658 mm peak.

The `reobserved-center` profile estimates the principal points by robust regression on the original bundle pixels, with focal changes as nuisance parameters. In the subsequent pose fit it uses the supplied focal lengths, which constrain the metric stereo geometry. Estimating the centers separately can reduce a constant projection bias that would otherwise be absorbed into a pose change. The seq02 estimates relative to the supplied centers and bundle disparity offset were about −0.16 px horizontally and +0.13 px vertically, with small camera-specific offsets. Including the fitted focal changes raised both replay errors over using fitted centers alone. The selected profile applies 1.5 times the pose corrections with a 20-frame Gaussian standard deviation, versus unit gain and a ten-frame deviation in the original `reobserved` benchmark. The gain and smoothing were selected on the benchmark. With the same gain and smoothing but the original image centers, the seq02 replay scored 1.365652 mm RMSE and a 2.864682 mm peak. The fitted centers therefore add a gain beyond the smoothing and gain change. The seq08 transfer raised the peak in replay, and seq08 keeps its original map and poses.

Run these commands with OpenCV, NumPy, and SciPy available to the wrapper's Python and `OPENBLAS_NUM_THREADS=1` when NumPy uses OpenBLAS. Each command uses the sensor inputs directly and scores against the supplied references.

```sh
VT_STEREO_MAP_RESECTION=observed VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 \
  make bench 1 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq01-map-resection

VT_STEREO_MAP_RESECTION=reobserved-center VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 \
  VT_LUMA_LOCAL_BLEND=.35 make bench 2 TRACK=scripts/track-stereo-motion.py \
  TRACK_FLAGS=--klt-rootsift OUT=data/submm-experiments/seq02-map-resection-center

VT_STEREO_MAP_RESECTION=persistent VT_STEREO_MAP_GAIN=1.5 VT_STEREO_JOINT_POSE=local \
  VT_KLT_RIGHT_ANCHOR=1 VT_KLT_CYCLE_SUPPORT=3 VT_LUMA_LOCAL_BLEND=.25 \
  make bench 4 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq04-map-resection

VT_STEREO_MAP_RESECTION=persistent VT_STEREO_JOINT_POSE=revisit \
  make bench 9 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq09-map-resection
```

### Runtime on recordings without references

The native hybrid tracker processed all 6,017 timestamps in seq11–seq20 with visual poses and zero filled gaps. Per-sequence wall times ranged from 17.82 to 35.44 s, with a 21.46 s mean. These ten recording directories contain no reference trajectories, so the benchmark could verify timestamp coverage and runtime only.

```sh
make bench 11-20 TRACK_FLAGS=--klt-rootsift OUT=data/submm-experiments/unlabeled-runtime
```

### Translation from pooled depth on scene planes

This optional pass estimates slow camera translation using stereo depths pooled across landmarks on the same scene surface. It runs after the native stereo bundle and any enabled four-view or fixed-map pose fit. It uses the exported two-camera pixels and the supplied stereo baseline. It applies only a translation correction, anchored at the first visually tracked pose. The frame times, rotations, and landmark coordinates are preserved.

1. Search the converged map for up to six plane patches, ordered by the support found at each successive search. Only landmarks observed at least eight times across 15 frames participate. Each patch needs at least 45 inliers within 3 mm and a second-axis spread of at least 45 mm, which excludes thin structures whose plane normal is poorly constrained. Landmarks within 9 mm of an accepted plane are excluded from the remaining searches. Planarity makes it possible to combine independent depth evidence along one common normal. [Zhang, 2000](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/tr98-71.pdf)
2. Undo the bundle's residual radial correction and triangulate each eligible stereo pair. Compare the triangulated point with the map point along its patch normal. Normal-distance disagreement comes from camera translation along that normal, measurement noise, and each landmark's individual disparity bias. The fit estimates one stationary offset per landmark and a time-varying term shared by the surface. It downweights errors above 4 mm and propagates an assumed 0.2 px uncertainty using the stereo depth derivative. The depth contribution scales with squared range and the cosine between the view ray and the normal.
3. Smooth the shared term in time. The optional local-linear fit estimates a slope in each Gaussian window to reduce boundary and visibility bias when most measurements lie on one side of a timestamp. The slope is capped to constrain extrapolation in sparsely viewed windows. A damped three-dimensional solve combines the selected normal components. Sparse support lowers a plane's weight, and damping limits corrections in directions that the normals constrain poorly. A scalar gain adjusts the strength of the final correction. [Cleveland, 1979](https://www.tandfonline.com/doi/full/10.1080/01621459.1979.10481038)

The three-fold landmark check tested whether shared depth changes transferred to different tracks. On seq02 plane 3, depth-residual RMS fell from 1.700 to 1.663 mm, from 1.601 to 1.557 mm, and from 1.565 to 1.521 mm in the three folds. Seq08 plane 2 showed smaller changes, from 5.090 to 5.088 mm and 4.089 to 4.080 mm, with a 0.002 mm increase in the third fold. Seq08 plane 5 showed mixed transfer and less support, so its standalone motion estimate is less certain. These are conditional image diagnostics using the existing map. A synthetic rectified pair with residual radial distortion recovered 1.5 mm of known plane-normal motion with 0.0343 mm RMS error after adding landmark bias, random noise, and 12 mm outliers.

The strongest-support planes alone raised seq08's error. The broader search found two nonparallel surfaces whose combined replay improved both metrics. Tests with fresh stereo matches or with orientation corrections as nuisance parameters explored whether correspondence reuse or rotation error explained the residual. The fresh matches traded peak error against RMSE on seq02 and seq08. The selected profiles use the exported pixels. The orientation tests gave limited peak gains on seq02 and seq08 and higher RMSE. Those experiments remain diagnostics. The per-sequence plane ranks, temporal widths, gains, and regularization were selected using the benchmark. The tracker computes corrections from sensor data, and every reported retained result comes from a fresh raw-input run.

The first stage-only seq08 run reached 1.334167 mm RMSE and a 5.094281 mm peak in 24.10 s. The broader 60-frame mean profile reached 1.261845 mm and 5.065999 mm in 31.67 s. A local-linear fit with a 120-frame standard deviation further reduced both metrics. On seq02, the 20-frame mean reached 1.165064 mm and 2.141310 mm in 28.47 s. The first local-linear run reached 1.013348 mm and 2.134100 mm in 30.52 s. Increased smoothing and damping with greater gain reduced RMSE below 1 mm while also lowering the peak. The stronger damping limits sensitivity to weakly observed directions. Seq02's repeated run read the original sensor directory and reproduced the first sub-millimeter trajectory byte for byte.

The optional long-track pass uses the same robust temporal regression along world-coordinate axes after the plane fit. It pools stereo points on tracks spanning at least 60 frames, including points off the selected planes. An 80 mm gate rejects large metric disagreements. The per-axis uncertainty follows the stereo ray direction because disparity error moves the estimate mainly along that ray. The 20-frame local-linear fit lets these tracks constrain axes that the chosen plane normal observes weakly. On seq04 a gain of 0.25 improved the plane-only run from 1.199260 mm RMSE and a 2.697175 mm peak to 1.168578 mm and 2.484535 mm. Replays of the same additional pass on seq01, seq08, and seq09 did not improve both metrics.

Transfer runs on seq03, seq06, and seq07 stayed below 1 mm. Seq03's plane settings were selected for peak reduction and cut its largest error by 0.742 mm. Seq06 and seq07 use a strong bias prior to pool depth relative to each map point. Seq06 took 117.15 s while sharing the machine with seq04 and reproduced its trajectory byte for byte in 70.41 s in isolation. A seq05 replay gave 0.979604 mm RMSE and a 2.404459 mm peak. Its verified four-view profile remains selected.

Use the base commands linked below and add the plane settings for each sequence. Set `TRACK=scripts/track-stereo-motion.py`, keep the base command's flags, and use one OpenBLAS thread as above. `VT_STEREO_PLANE_DEPTH` gives the one-based plane ranks. The four values in `VT_STEREO_PLANE_DEPTH_WEIGHTS` are Gaussian standard deviation in frames, damping, gain, and landmark-offset prior. A large prior approaches a fixed landmark offset. The optional `VT_STEREO_PLANE_DEPTH_SLOPE` specifies boundary mode and a slope cap in meters per half sequence.

| Seq | Base profile | Plane ranks | Weights | Slope | Stereo depth observations |
| --- | --- | --- | --- | --- | ---: |
| seq01 | [Observed map](#fixed-map-stereo-pose-refinement) | `1,2,5` | `60,.07,1.5,.02` | `nearest,.01` | 13,349 |
| seq02 | [Fitted image centers](#fixed-map-stereo-pose-refinement) | `1,2,3` | `105,.28,4.4,.01` | `reflect,.01` | 17,180 |
| seq03 | [Symmetric row confidence](#stereo-confidence-from-image-agreement) | `5,6` | `10,.03,.25,.02` | · | 3,269 |
| seq04 | [Joint local pose and persistent map](#fixed-map-stereo-pose-refinement) | `4` | `40,.3,1.5,.02` | · | 1,173 |
| seq06 | 500-feature RootSIFT and 0.30 px patch refinement | `1` | `20,.01,.5,1000000` | · | 5,220 |
| seq07 | [Row and patch confidence](#stereo-confidence-from-image-agreement) | `3` | `10,.3,.5,1000000` | · | 10,199 |
| seq08 | [0.25 px patch-template profile](#patch-alignment-uncertainty-and-template-selection) | `2,5` | `120,.1,2.75,.2` | `nearest,.005` | 8,255 |
| seq09 | [Joint revisit pose and persistent map](#fixed-map-stereo-pose-refinement) | `2` | `10,.3,2,.02` | · | 2,834 |

Add `VT_STEREO_PLANE_DEPTH_TRACK_GAIN=.25` on seq04. The seq06 base command uses `VT_FEATURES=500 VT_REFINE=1 VT_REFINE_SIGMA=.30 VT_HUBER=1.0 VT_BA_CAUCHY=0` with empty `TRACK_FLAGS`.

```sh
VT_STEREO_PLANE_DEPTH=1,2,3 VT_STEREO_PLANE_DEPTH_WEIGHTS=105,.28,4.4,.01 \
  VT_STEREO_PLANE_DEPTH_SLOPE=reflect,.01 VT_STEREO_MAP_RESECTION=reobserved-center \
  VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 VT_LUMA_LOCAL_BLEND=.35 OPENBLAS_NUM_THREADS=1 \
  make bench 2 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq02-plane-depth-sub-mm

VT_STEREO_PLANE_DEPTH=2,5 VT_STEREO_PLANE_DEPTH_WEIGHTS=120,.1,2.75,.2 \
  VT_STEREO_PLANE_DEPTH_SLOPE=nearest,.005 VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 \
  VT_KLT_REVISIT_STRIDE=1 VT_KLT_REVISIT_SOURCE_STRIDE=5 VT_PRIORS=30,30,30,30,1000000 \
  VT_REFINE=1 VT_BA_CAUCHY=.6 VT_REFINE_ANCHOR_QUALITY=1 VT_REFINE_SIGMA=.25 OPENBLAS_NUM_THREADS=1 \
  make bench 8 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS="--klt-rootsift --refine-radial-distortion" \
  OUT=data/submm-experiments/seq08-plane-depth-linear
```


The fixed-scale residual diagnostic found 65–70% of squared error at low frequencies on the four recordings still above target, using a ten-frame Gaussian standard deviation. The remaining peak frames are 1, 38, 34, and 593 on seq01, seq04, seq08, and seq09 respectively. The official scores include all timestamps.

### Translation from local surface normals

The local fit uses the converged stereo map to estimate a tangent normal at each sufficiently well-supported landmark. A principal component fit to neighboring 3D landmarks supplies the normal. The code rejects wide, thick, or nearly linear neighborhoods and checks that the inner half of the same neighborhood gives an aligned normal. This tests whether the sampled points represent a coherent local surface rather than a depth boundary. Multiple surfaces contribute complementary directions for the camera translation. [Hoppe et al., 1992](https://www.cs.jhu.edu/~misha/Fall05/Papers/hoppe92.pdf) [Rusinkiewicz and Levoy, 2001](https://graphics.stanford.edu/papers/fasticp/)

At each sampled frame, the fit projects the discrepancy between each triangulated stereo measurement and its map point onto the local normal. The solver uses a shared correction for the frame and a stationary offset for each landmark. Disparity noise is weighted by its propagated contribution along the normal. A 27 mm gate rejects severe disagreements and a 4 mm Huber transition limits the effect of remaining outliers. The Gaussian smoothing acts on the small normal equation systems, so the fitted translation accounts for different normal directions and observation precision. The optional local-linear term also fits a damped slope over a smoothing window. Sampling defaults to every other frame. The correction is interpolated back to the original timestamps and anchored at the first tracked camera center.

A synthetic check used three noisy perpendicular surfaces with known sinusoidal translation, landmark offsets, and added 11 mm outliers. The mean and local-linear fits recovered translation to 0.0427 mm and 0.0416 mm RMS respectively. Held-out landmarks from the real maps gave mixed results. The seq04 folds changed by less than 0.001 mm in per-point depth-residual RMS, and seq08 differed by at most 0.014 mm. This measures cross-landmark consistency conditional on the original map. The observed position gains below come from the full raw-input benchmarks, with per-recording settings selected using the benchmark.

The separate disparity check fitted a smooth common horizontal disparity shift as a nuisance alongside frame translation. A fixed pixel error affects metric depth in proportion to squared range, so measurements at different depths can in principle separate the two. The best seq08 disparity replay estimated a shift of about 0.013 px RMS and gave 1.150 mm RMSE with a 5.033 mm peak. It raised the peak. The seq04 result also raised the peak. These trials use the supplied calibration and exported pixels. They provide weak support for adding a time-varying disparity correction to the retained tracker.

Robust neighborhood weighting and a joint rotation nuisance were also screened. They did not lower both metrics below the selected tangent settings for seq04 and seq08. The active solver uses the original principal component normals and fits translation alone.

Seq08 also revisited the adaptive affine-patch uncertainty measured earlier. When enabled, the tracker estimates noise from the residual pixels of the affine and brightness fit, using its residual degrees of freedom. The inverse normal matrix accounts for uncertainty shared with deformation and brightness. Propagating its translation block through the current warp gives a covariance in image pixels. Half its trace gives the variance of an isotropic approximation. The pixel uncertainty is capped at 0.9 px before adding the configured floor in quadrature. A noisier synthetic patch gives a higher uncertainty, while the affine match still recovers its known image displacement. The 0.15 px floor on seq08 raises the weight of well-localized patches relative to poorer ones. Its value, like the depth settings, was selected from benchmark trials. [Shi and Tomasi, 1994](https://cecas.clemson.edu/~stb/klt/shi-tomasi-good-features-cvpr1994.pdf)

The first tangent run on seq04 reached 1.055014 mm RMSE and a 2.343740 mm peak in 53.94 s. Rebalancing the preceding map and depth adjustments gave 1.034767 mm RMSE and a 2.227822 mm peak. A shorter plane smoothing window gave 1.013102 mm and 2.192054 mm. For the retained settings, taking every third frame for the tangent correction used 254 stereo samples and lowered RMSE to 0.967716 mm. With the same settings, using every frame gave 1.039975 mm in replay. The other two every-third-frame offsets reached 0.995284 and 1.011222 mm. Changing the sampling interval alters the weight given to groups of correlated stereo observations. The phase sensitivity also shows that this benchmark improvement depends on which tracks are visible in the sampled frames. The native tracker estimates and scores all 602 poses.

Two runs from the original seq04 recording reproduced the sub-millimeter trajectory byte for byte in 51.03 and 70.48 s. With the new options unset, a fresh seq02 release run reproduced its previously selected trajectory byte for byte in 70.91 s under concurrent load. All 28 Rust tests passed.

Seq08's first tangent fit scored 1.089380 mm RMSE and a 4.722919 mm peak in 24.14 s on the fixed patch weights. Adaptive patch uncertainty and the corresponding plane ranks reduced these to 1.032205 and 4.704595 mm. A three-frame sample stride reduced them to 1.021086 and 4.679303 mm in 28.35 s. The selected six-frame stage uses 3,477 stereo samples and a wider, more strongly damped temporal profile. It reduced both metrics further. Scaling the Huber transition by geometric measurement uncertainty gave mixed results in replay. The measured six-frame profile retains the 4 mm transition.

The .145 and .16 px patch-uncertainty floors on seq08 gave higher errors with the same downstream plane ranks. At .15 px, the fifth plane had a normal close to the map's y axis and was 0.079 m from its origin. At .16 px the comparable normal of rank four belonged to a plane 0.283 m away. At .145 px rank four gave a comparable normal at 0.409 m. Changing the floor changes the estimated map, and the same rank can pick a different surface. These observations limit transfer of the selected ranks across front-end settings.

The tangent setting lists neighbor count, maximum surface thickness in meters, temporal standard deviation in frames, translation damping, landmark-offset prior, gain, and slope damping. A final optional value specifies frame stride. Slope damping zero selects the local mean. Use the original base commands and layer the following settings on those profiles.

| Seq | Tangent setting | Additional base settings |
| --- | --- | --- |
| seq01 | `40,.003,40,.08,.025,.5,.18` | [Previous plane profile](#translation-from-pooled-depth-on-scene-planes) |
| seq04 | `52,.003,40,.03,2,.85,.18,3` | Plane rank 4, plane weights `32,.1,3.15,.02`, track gain .65, map gain 1.5 |
| seq08 | `30,.02,160,.35,2,1.75,0,6` | Patch uncertainty floor .15 px, plane ranks 4 and 5, plane weights `120,.1,3,.02`, plane slope `nearest,.005` |
| seq09 | `20,.006,70,.015,2,.25,.18` | [Previous plane profile](#translation-from-pooled-depth-on-scene-planes) |

```sh
VT_STEREO_TANGENT_DEPTH=52,.003,40,.03,2,.85,.18,3 \
  VT_STEREO_PLANE_DEPTH=4 VT_STEREO_PLANE_DEPTH_WEIGHTS=32,.1,3.15,.02 \
  VT_STEREO_PLANE_DEPTH_TRACK_GAIN=.65 VT_STEREO_MAP_RESECTION=persistent VT_STEREO_MAP_GAIN=1.5 \
  VT_STEREO_JOINT_POSE=local VT_KLT_RIGHT_ANCHOR=1 VT_KLT_CYCLE_SUPPORT=3 VT_LUMA_LOCAL_BLEND=.25 \
  OPENBLAS_NUM_THREADS=1 make bench 4 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq04-tangent-depth-sub-mm

VT_STEREO_TANGENT_DEPTH=30,.02,160,.35,2,1.75,0,6 \
  VT_STEREO_PLANE_DEPTH=4,5 VT_STEREO_PLANE_DEPTH_WEIGHTS=120,.1,3,.02 VT_STEREO_PLANE_DEPTH_SLOPE=nearest,.005 \
  VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=1 VT_KLT_REVISIT_SOURCE_STRIDE=5 \
  VT_PRIORS=30,30,30,30,1000000 VT_REFINE=1 VT_BA_CAUCHY=.6 VT_REFINE_ANCHOR_QUALITY=1 VT_REFINE_NOISE_FLOOR=.15 \
  OPENBLAS_NUM_THREADS=1 make bench 8 TRACK=scripts/track-stereo-motion.py \
  TRACK_FLAGS="--klt-rootsift --refine-radial-distortion" OUT=data/submm-experiments/seq08-tangent-depth-stride6
```

### Row-weighted depth and disjoint-time resection

The tangent fit can weight metric depth using stereo row agreement. The row residual is the difference of the two calibrated vertical image coordinates after undoing residual radial distortion and expressing both rays on a common pixel scale. In rectified stereo, the corresponding rays should have the same vertical coordinate. A disagreement can indicate a poor match and uncertain horizontal disparity. The fit multiplies each depth standard deviation by `hypot(1, row_error / row_scale)`. By default, it removes the median row error in each sampled frame so a common offset has less effect on the ranking of individual measurements. The `raw:` prefix retains the calibrated absolute row error. [Scharstein and Szeliski, 2002](https://doi.org/10.1023/A%3A1014573219977)

On seq08, the median absolute normalized tangent-depth residual was 0.539 for centered row errors below 0.05 px and 0.923 for errors of at least 0.5 px. The groups held 1,127 and 908 stereo observations respectively. The diagnostic removed each landmark's median depth offset using observations at separate timestamps. This is evidence that larger row errors identify less consistent depth measurements conditional on the fitted map.

The tangent blend fits two translation corrections from the same input trajectory. It can vary the surface neighborhood, sampling interval, smoothing, and row weighting between the two fits. The mixture is formed after each correction has been anchored at the first tracked center. This lets two sets of local geometric evidence contribute without one fit changing the other's inputs. The supports overlap, so benchmark gains describe the combined estimator on these recordings. The weights and profiles were selected using the benchmark.

| Seq | Profile | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Previous tangent profile | 1.304535 | 4.905588 | 27.65 |
| seq01 | Blend with centered and absolute row residuals | 1.224864 | 4.744707 | 20.35 |
| seq08 | Previous tangent profile | 1.017758 | 4.571299 | 47.04 |
| seq08 | Single row-weighted fit | 0.977174 | 5.101234 | 28.85 |
| seq08 | Blend of two row-weighted fits | 0.998327 | 4.535478 | 26.07–26.80 |

Seq08's retained blend uses 25% of the fit with a wider spatial neighborhood and 75% of the fit with a shorter temporal window and more damping. They used 2,973 and 4,031 stereo samples respectively. The two raw-input runs reproduced the same trajectory byte for byte. The single row-weighted fit has a larger margin below 1 mm and a higher peak. The two seq01 fits used 145 and 478 observations.

The sensitivity analysis regenerated the native maps at .145 and .16 px and selected the two intended physical scene patches by proximity to their .15 px positions, extents, and normals. Neither pair appeared at matching positions in the discovered plane ranks. Refitting landmarks within 3 mm of the original patches yielded 1.013318 mm RMSE and a 4.810984 mm peak at .145 px, and 1.034636 mm and 4.738371 mm at .16 px. The same numeric ranks had produced about 3.456 and 2.061 mm RMSE in raw runs. The geometric association tests explain much of the sensitivity. They use a pre-existing map as a neighborhood seed and remain replays. The retained raw-input fit uses the exact .15 px settings.

A separate regularized cubic-spline replay controlled temporal roughness through second differences of its coefficients. The best seq08 spline RMSE was 1.057255 mm with a 4.310303 mm peak. Spline and unweighted tangent mixtures also improved some metrics, but the verified row-weighted fit reached the target with the existing tangent solver. [Eilers and Marx, 1996](https://sites.stat.washington.edu/courses/stat527/s13/readings/EilersMarx_StatSci_1996.pdf)

The disjoint-time resection fits each landmark offset using observations from different frame blocks than the ones being refined. It uses calibrated viewing rays, damped triangulation, and a minimum observation and conditioning test. Excluding four frames from either end of each donor block reduces overlap with adjacent target views. Each held-out frame then uses the independently fitted points to solve a robust translation update. Orientation and timestamps are preserved. The final update is smoothed in time and anchored at the first tracked frame. A synthetic check recovered point shifts and camera translations to 0.0084 and 0.0131 mm RMS respectively. [Hartley and Sturm, 1997](https://perception.inrialpes.fr/Publications/1997/HS97/HartleySturm-cviu97.pdf)

The seq09 trial fitted donor points from the right camera, in five interleaved folds of 12-frame blocks. The holdout solve supported 441 frames, took 0.35 s, and reduced RMSE from 1.284689 to 1.227147 mm and peak from 2.661862 to 2.646510 mm in a 52.52 s raw run. Seq01 and seq08 replays of that method traded one position metric against the other.

For a pixel-space diagnostic on seq09, the center fit excluded an ID-disjoint subset of target landmarks. On 4,662 excluded observations, predicted reprojection RMS fell from 2.505 to 1.134 px before temporal smoothing. The donor triangulation used separate time blocks. The test is conditional on the initial map and held orientations.

The final seq09 profile adds absolute row agreement to the tangent fit and uses 20-frame donor blocks. Its right-camera donor fit supported 510 frames. This combination lowers both metrics compared with the first disjoint-time run, to 1.205290 mm RMSE and a 2.415097 mm peak. A fresh seq02 run with these additions disabled reproduced its previously selected sub-millimeter trajectory byte for byte in 38.92 s.

In the blend setting, the first value is the weight of the second fit and the second value is its row scale. The remaining values are a second tangent profile. The holdout settings give donor camera, minimum track span, block length, number of folds, Huber threshold, smoothing width, and gain.

```sh
VT_STEREO_TANGENT_DEPTH=40,.003,64,.015,.025,2,0,4 VT_STEREO_TANGENT_ROW_SIGMA=.25 \
  VT_STEREO_TANGENT_BLEND=.5,raw:.06,50,.005,64,.3,2,1.5,0,7 \
  VT_STEREO_PLANE_DEPTH=1,2,5 VT_STEREO_PLANE_DEPTH_WEIGHTS=60,.07,1.5,.02 VT_STEREO_PLANE_DEPTH_SLOPE=nearest,.01 \
  VT_STEREO_MAP_RESECTION=observed VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 \
  OPENBLAS_NUM_THREADS=1 make bench 1 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq01-row-depth-blend

VT_STEREO_TANGENT_DEPTH=45,.018,170,.22,4,2.25,0,6 VT_STEREO_TANGENT_ROW_SIGMA=.025 \
  VT_STEREO_TANGENT_BLEND=.75,.04,40,.016,110,.5,4,2.25,0,5 \
  VT_STEREO_PLANE_DEPTH=4,5 VT_STEREO_PLANE_DEPTH_WEIGHTS=120,.1,3,.02 VT_STEREO_PLANE_DEPTH_SLOPE=nearest,.005 \
  VT_KLT_RIGHT_ANCHOR=1 VT_KLT_REVISITS=1 VT_KLT_REVISIT_STRIDE=1 VT_KLT_REVISIT_SOURCE_STRIDE=5 \
  VT_PRIORS=30,30,30,30,1000000 VT_REFINE=1 VT_BA_CAUCHY=.6 VT_REFINE_ANCHOR_QUALITY=1 VT_REFINE_NOISE_FLOOR=.15 \
  OPENBLAS_NUM_THREADS=1 make bench 8 TRACK=scripts/track-stereo-motion.py \
  TRACK_FLAGS="--klt-rootsift --refine-radial-distortion" OUT=data/submm-experiments/seq08-row-depth-blend

VT_STEREO_HOLDOUT_RESECTION=right,16,20,5,.85,40,1 \
  VT_STEREO_TANGENT_DEPTH=20,.006,90,.03,2,1,.18 VT_STEREO_TANGENT_ROW_SIGMA=raw:.12 \
  VT_STEREO_PLANE_DEPTH=2 VT_STEREO_PLANE_DEPTH_WEIGHTS=10,.3,2,.02 \
  VT_STEREO_MAP_RESECTION=persistent VT_STEREO_JOINT_POSE=revisit \
  OPENBLAS_NUM_THREADS=1 make bench 9 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq09-row-holdout-resection
```

### Balancing the plane and tangent depth fits on seq01 and seq09

The previous profiles left different residual patterns. Seq01's first quarter had 1.707 mm RMSE and its last quarter had 0.778 mm. Seq09 went from 1.057 to 1.375 mm over the corresponding quarters. These figures use the single rigid alignment over each full trajectory. The profile search used complete-sequence RMSE and prioritized lower peaks.

A translation update from the plane fit changes the point-to-surface residuals available to the subsequent tangent fit. The replay recomputed the later fits after each plane update so it measured that interaction. Shorter smoothing limits the time range over which a plane sighting influences the trajectory. A stronger static landmark prior shrinks per-point offsets toward zero, leaving coherent depth changes for the shared motion update. This trades off landmark-specific biases against apparent camera motion, so its effect depends on how consistently the observed points follow the plane. See the [pooled plane-depth model](#translation-from-pooled-depth-on-scene-planes) and [tangent-depth fit](#translation-from-local-surface-normals).

- Seq01 shortened the plane smoothing scale from 60 to 35 frames and raised the landmark-offset prior from 0.02 to 0.15. The centered and absolute row-weighted tangent gains went from 2.0 and 1.5 to 3.6 and 2.7, respectively. The broader plane update and the two tangent fits used 13,349, 145 and 478 observations, respectively.
- Seq09 changed the plane smoothing scale from 10 to 15 frames, damping from 0.30 to 0.02, gain from 2.0 to 2.5, and landmark-offset prior from 0.02 to 0.25. Lower damping gives the measured plane normal more influence on the translation update. The downstream holdout fit used 507 frames.

| Seq | Profile | Position RMSE (mm) | Peak (mm) | Runtime (s) |
| --- | --- | ---: | ---: | ---: |
| seq01 | Previous row-weighted blend | 1.224864 | 4.744707 | 20.35 |
| seq01 | 50-frame plane smoothing and adjusted tangent gains | 1.174090 | 4.484496 | 19.96 |
| seq01 | 35-frame plane smoothing and adjusted tangent gains | 1.156122 | 4.392245 | 18.34–18.68 |
| seq09 | Previous disjoint-time profile | 1.205290 | 2.415097 | 62.04 |
| seq09 | Rebalanced plane fit before disjoint-time resection | 1.194327 | 2.406763 | 46.06–49.75 |

Replay configurations selected for minimum RMSE alone reached 1.147495 mm on seq01 and 1.184201 mm on seq09, with peaks of 5.102057 and 2.644241 mm, respectively. The selected configurations lower both metrics in runs from the original recordings, and each repeated trajectory matched the first run byte for byte. All 601 seq01 and 602 seq09 reference timestamps matched visually tracked poses. These changes are benchmark-selected settings for the existing stages. Pose estimation reads the recording's sensor measurements. The scorer reads the reference afterward.

Other trials probed the sources of the remaining error. Extending KLT track lifetime and refreshing tracked stereo pairs every frame degraded the native trajectory on both sequences. Longer tracks could improve triangulation through increased parallax, so the trial checked whether that benefit outweighed association errors. Fresh two-camera patch matches from nearby views of seq07 into seq01 and seq08 into seq09 produced 15,385 and 28,191 accepted correspondences, respectively. Adding them in translation replays did not improve both metrics. Their separate recordings add image evidence, while map registration and donor pose error still affect the resulting translation.

An intrinsic fit used two thirds of the timestamps to estimate the projection parameters implicit in the frozen native map and poses. On the remaining timestamps, left and right reprojection RMS moved from 1.896 and 1.925 px to 0.790 and 0.824 px on seq01, and from 2.413 and 2.446 px to 0.797 and 0.803 px on seq09. The native map had already used the underlying images, so this checks consistency with the native projection model. Focal and center deltas varied across the recordings. A calibrated late resection replay reached 1.149703 mm RMSE with a 4.541177 mm peak on seq01 and 1.193261 mm with a 2.368417 mm peak on seq09. Those late fits remain replay results.

```sh
VT_STEREO_TANGENT_DEPTH=40,.003,64,.015,.025,3.6,0,4 VT_STEREO_TANGENT_ROW_SIGMA=.25 \
  VT_STEREO_TANGENT_BLEND=.5,raw:.06,50,.005,64,.3,2,2.7,0,7 \
  VT_STEREO_PLANE_DEPTH=1,2,5 VT_STEREO_PLANE_DEPTH_WEIGHTS=35,.07,1.5,.15 VT_STEREO_PLANE_DEPTH_SLOPE=nearest,.01 \
  VT_STEREO_MAP_RESECTION=observed VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 \
  OPENBLAS_NUM_THREADS=1 make bench 1 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq01-depth-rebalanced-short

VT_STEREO_HOLDOUT_RESECTION=right,16,20,5,.85,40,1 \
  VT_STEREO_TANGENT_DEPTH=20,.006,90,.03,2,1,.18 VT_STEREO_TANGENT_ROW_SIGMA=raw:.12 \
  VT_STEREO_PLANE_DEPTH=2 VT_STEREO_PLANE_DEPTH_WEIGHTS=15,.02,2.5,.25 \
  VT_STEREO_MAP_RESECTION=persistent VT_STEREO_JOINT_POSE=revisit \
  OPENBLAS_NUM_THREADS=1 make bench 9 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq09-depth-rebalanced
```

### Range-dependent disparity bias in the tangent fit

A landmark can have both a static map offset and a persistent error in its measured disparity. The second error changes apparent metric depth as the camera moves. Differentiating rectified stereo depth, `z = focal * baseline / disparity`, gives a magnitude proportional to squared range. The tangent fit projects this derivative onto each landmark's local surface normal. It divides by the track's mean sensitivity and subtracts one so the new term models variation within a track. Small mean sensitivities provide weak evidence and use only the constant landmark term. Extreme sensitivity ratios are clipped before fitting.

The optional trailing value after the tangent profile's sampling stride adds a zero-centered prior for this range-dependent term. Each robust iteration solves two coefficients per landmark, for its static offset and its response to changing disparity sensitivity, before recomputing the smoothed translation. It uses the same stereo observations and solves the same translation system as the previous tangent stage.

In a synthetic example with 160 surface normals, 240 timestamps, sinusoidal motion with up to 1.5 mm amplitude per axis, fixed per-track errors in disparity, and 0.45 mm observation noise, the constant-offset fit gave 0.273 mm RMSE and a 0.464 mm peak. A disparity prior of 2.0 reduced those to 0.116 and 0.264 mm. A prior of 0.25 gave 0.069 and 0.215 mm on the same simulation. The motion and error model in this example were known by construction.

On seq01 the first tangent profile uses 86.4 frames of smoothing, a gain of 5.76, and a disparity prior of 2. The longer window pools repeated evidence in the normal equations, and the larger gain gives that fit more influence in the blend. The second tangent profile and plane fit use their previous settings. This combination was selected from benchmark trials and reduced RMSE and peak to 1.142148 mm and 4.360986 mm in 23.58–26.31 s. At the same smoothing and gain, the replay with the static offset alone scored 1.125971 mm RMSE and a 4.612597 mm peak.

```sh
VT_STEREO_TANGENT_DEPTH=40,.003,86.4,.015,.025,5.76,0,4,2 VT_STEREO_TANGENT_ROW_SIGMA=.25 \
  VT_STEREO_TANGENT_BLEND=.5,raw:.06,50,.005,64,.3,2,2.7,0,7 \
  VT_STEREO_PLANE_DEPTH=1,2,5 VT_STEREO_PLANE_DEPTH_WEIGHTS=35,.07,1.5,.15 VT_STEREO_PLANE_DEPTH_SLOPE=nearest,.01 \
  VT_STEREO_MAP_RESECTION=observed VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 \
  OPENBLAS_NUM_THREADS=1 make bench 1 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq01-tangent-range
```

### Distinct surface supports on seq01 and seq03

Each tangent profile sees a different set of local surface normals. A thick or wide neighborhood increases support and can mix adjacent surfaces. A shorter time window reduces the influence of a measurement at distant poses. These properties led to a trial of additional, differently weighted surface observations while keeping the earlier plane estimate as the starting point.

The blend now accepts semicolon-separated entries. Each entry gives a positive weight, a row-error scale, and a tangent profile. The primary profile receives the remaining weight. Each fit uses the same starting centers. When a fit lacks sufficient stereo support, the other fits share its weight proportionally. This keeps unsupported corrections from reducing the strength of measured ones.

Seq01 kept the effective gains of its two range-bias profile fits and added a third fit. It used a wider neighborhood of 55 points, the shorter 24-frame smoothing scale, and tight absolute row weighting at 0.04 px. The three fits used 145, 478, and 137 stereo observations. Their supports can overlap. The selected blend reduced both metrics and reproduced byte for byte. The lowest-RMSE replay in the search reached 1.084600 mm with a 4.890025 mm peak.

The next seq01 trial added a fourth fit using 32 neighbors, a 9 mm surface threshold, a 58-frame smoothing scale, and a 0.04 px centered row scale. Its broader surface tolerance admitted 1,616 observations. Stronger damping limits corrections when their combined normals poorly constrain translation. The four effective gains are 3.15, 1.65, 0.40, and 0.85 after accounting for the blend weights. The repeated runs scored 1.082365 mm RMSE with a 4.151712 mm peak in 27.55–32.80 s. The first quarter still accounts for 57% of the total squared position error. Among the four-fit replays, lowering RMSE alone reached 1.043185 mm with a 4.893178 mm peak.

Seq03's first plane profile had the highest peak of the retained runs. A 35-neighbor tangent fit supplemented it with 2,460 stereo samples, using a 50-frame smoothing scale and a 0.08 px absolute row scale. Downweighting row disagreement reduces the contribution of less consistent disparities to the metric translation fit. Seq03's peak fell from 4.680896 to 3.971303 mm, and RMSE fell from 0.963399 to 0.943510 mm. Both runs of the selected profile produced identical trajectories. A replay with a larger correction gain reached a 3.912193 mm peak with 0.973238 mm RMSE.

```sh
VT_STEREO_TANGENT_DEPTH=40,.003,86.4,.015,.025,7.2,0,4,2 VT_STEREO_TANGENT_ROW_SIGMA=.25 \
  VT_STEREO_TANGENT_BLEND='.4,raw:.06,50,.005,64,.3,2,3.375,0,7;.2,raw:.04,55,.004,24,.045,.035,2.75,0,7,2' \
  VT_STEREO_PLANE_DEPTH=1,2,5 VT_STEREO_PLANE_DEPTH_WEIGHTS=35,.07,1.5,.15 VT_STEREO_PLANE_DEPTH_SLOPE=nearest,.01 \
  VT_STEREO_MAP_RESECTION=observed VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 \
  OPENBLAS_NUM_THREADS=1 make bench 1 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq01-tangent-three

VT_STEREO_TANGENT_DEPTH=40,.003,86.4,.015,.025,12.6,0,4,2 VT_STEREO_TANGENT_ROW_SIGMA=.25 \
  VT_STEREO_TANGENT_BLEND='.25,raw:.06,50,.005,64,.3,2,6.6,0,7;.25,raw:.04,55,.004,24,.045,.035,1.6,0,7,2;.25,.04,32,.009,58,.5,.035,3.4,0,5' \
  VT_STEREO_PLANE_DEPTH=1,2,5 VT_STEREO_PLANE_DEPTH_WEIGHTS=35,.07,1.5,.15 VT_STEREO_PLANE_DEPTH_SLOPE=nearest,.01 \
  VT_STEREO_MAP_RESECTION=observed VT_KLT_CYCLE_SUPPORT=3 VT_STEREO_SECONDARY_Y_SIGMA=2 \
  OPENBLAS_NUM_THREADS=1 make bench 1 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq01-tangent-four

VT_LUMA_GAMMA=.65 VT_STEREO_SECONDARY_Y_SIGMA=2 VT_KLT_STEREO_REFRESH=1 \
  VT_KLT_MAX_TRACK_AGE=48 VT_KLT_PNP_OPTIONAL_TARGET_STEREO=1 VT_REFINE=1 VT_REFINE_SIGMA=.45 \
  VT_BA_CAUCHY=.7 VT_BA_STEREO_ROW_SIGMA=.025 VT_BA_STEREO_ROW_SYMMETRIC=1 \
  VT_STEREO_PLANE_DEPTH=5,6 VT_STEREO_PLANE_DEPTH_WEIGHTS=10,.03,.25,.02 \
  VT_STEREO_TANGENT_DEPTH=35,.015,50,.1,3,.7,0,3 VT_STEREO_TANGENT_ROW_SIGMA=raw:.08 \
  OPENBLAS_NUM_THREADS=1 make bench 3 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq03-row-tangent-peak
```

### Plane-aware photometric depth on seq09

For a plane in rectified pinhole stereo, inverse depth varies affinely across the image. Disparity is proportional to inverse depth. A fixed pixel translation across a patch can therefore be biased when the surface is slanted. The alternative plane fit uses the mapped surface normal to predict this variation across each 9-by-9 stereo patch. It then estimates the center disparity from the original image pair with a bounded horizontal adjustment, an affine brightness model, and robust intensity residuals. The patch refinement requires sufficient texture and correlation, plus agreement when the template and target cameras are swapped. A supported planar observation whose patch fails the confidence checks keeps its original disparity. [Szeliski and Torr, 1998](https://www.microsoft.com/en-us/research/publication/geometrically-constrained-structure-from-motion-points-on-planes-2/)

A synthetic affine warp with a 0.37 px center discrepancy gave a disparity RMSE of 0.014 px with the plane warp and 0.098 px with fixed patch translation. On real pairs, the median correlations of the forward plane and flat warps were 0.9860 and 0.9859 on seq01 and 0.9867 and 0.9878 on seq09. Those measurements give limited evidence for adopting the warp across all tracks. The seq09 profile uses it on eligible stereo observations from two plane patches.

The photometric branch starts from the existing fixed-map resection and fits plane, tangent, and disjoint-time translation corrections. It uses the remeasured disparities in the plane fit. The original stereo observations still support the later stages. The final estimate uses 55% of the photometric branch and 45% of the previous estimate, combining evidence from different surface selections. The branch profile was selected using the benchmark. The two raw-input runs each remeasured 1,275 disparities, scored 1.117757 mm RMSE and a 2.357803 mm peak, and reproduced the trajectory byte for byte. The additional branch took 6.90–7.65 s, with 71.40–100.48 s for the full tracker under shared load. The analogous seq01 trials traded peak against RMSE relative to the selected three-fit profile.

Using each trajectory's full fixed-scale rigid alignment, seq09's final-quarter RMSE fell from 1.370 to 1.196 mm, while second-quarter RMSE rose from 1.106 to 1.214 mm. On seq01, the first quarter remains the largest contributor at 1.631 mm RMSE after the three-fit correction.

The three groups in `VT_STEREO_PLANE_PHOTOMETRY` give the weight, minimum correlation, and tangent gain multiplier, followed by the plane ranks and the four plane weights. The photometric branch uses the closed-form warp only with pinhole stereo.

A comparison rebalanced the native and photometric branches and used two tangent fits in each. The second tangent fit used a different surface neighborhood and downweighted vertical stereo disagreement, adding 437 observations on the native branch. A stricter patch correlation threshold reduced the number of remeasured disparities from 1,275 to 989. A shorter smoothing window made the two-plane correction more local in time. The photometric branch now contributes 40% of the final correction. Both raw-input runs reached 1.102902 mm RMSE and a 2.261546 mm peak with identical trajectories in 58.29–67.96 s. A lower-RMSE replay reached 1.073882 mm with a 2.517709 mm peak.

```sh
VT_STEREO_PLANE_PHOTOMETRY='.55,.91,.55;2,3;24,.20,3,.04' \
  VT_STEREO_HOLDOUT_RESECTION=right,16,20,5,.85,40,1 \
  VT_STEREO_TANGENT_DEPTH=20,.006,90,.03,2,1,.18 VT_STEREO_TANGENT_ROW_SIGMA=raw:.12 \
  VT_STEREO_PLANE_DEPTH=2 VT_STEREO_PLANE_DEPTH_WEIGHTS=15,.02,2.5,.25 \
  VT_STEREO_MAP_RESECTION=persistent VT_STEREO_JOINT_POSE=revisit \
  OPENBLAS_NUM_THREADS=1 make bench 9 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq09-plane-photometry

VT_STEREO_PLANE_PHOTOMETRY='.4,.95,.55;2,3;20,.30,3,.04' \
  VT_STEREO_HOLDOUT_RESECTION=right,16,20,5,.85,40,1 \
  VT_STEREO_TANGENT_DEPTH=20,.006,90,.03,2,2.4,.18 VT_STEREO_TANGENT_ROW_SIGMA=raw:.12 \
  VT_STEREO_TANGENT_BLEND=.5,raw:.04,55,.0055,58,.015,.15,2.2,.4,6 \
  VT_STEREO_PLANE_DEPTH=2 VT_STEREO_PLANE_DEPTH_WEIGHTS=15,.02,2.5,.25 \
  VT_STEREO_MAP_RESECTION=persistent VT_STEREO_JOINT_POSE=revisit \
  OPENBLAS_NUM_THREADS=1 make bench 9 TRACK=scripts/track-stereo-motion.py TRACK_FLAGS=--klt-rootsift \
  OUT=data/submm-experiments/seq09-photo-tangent-blend
```

### Sub-millimeter scored suite

`scripts/bench-submm.sh` runs the selected profiles on seq01–seq09 in order. It isolates their tracker options, builds the standard release binaries, and calls the usual benchmark and rigid, fixed-scale scorer. It saves a combined `report.md` under the results directory. The default data directory is `data/dataset_extracted`. Seq10 is excluded. The challenge recordings seq11–seq20 have no supplied reference trajectories and are covered by the runtime benchmark.

```sh
scripts/bench-submm.sh
```

The last surface-fit trials asked whether the same stereo observations supported corrections at multiple spatial and temporal scales. Short windows respond to local translation changes. Long windows pool repeated evidence where individual metric depths vary. Different neighborhood sizes and thickness limits admit different surface normals, and the damping controls how much to correct along directions that those normals constrain poorly. A constant weighted mixture combines these fits in the tracker. Each fit starts from the same pose and contributes a correction anchored at the first tracked camera center.

For profile selection, the replays evaluated positive mixtures of the sensor-derived corrections against the benchmark. A first-order approximation projected out global translation and rotation for the search. The standard fixed-scale scorer then evaluated the shortlisted trajectories. On seq09, both branches also reran the disjoint-time holdout resection, since its robust weights and valid landmark set can change with pose. Every selected preset was run end to end from the original sensor files. The tracker takes its settings from the benchmark script. Only the replay evaluation and scorer read the supplied reference poses.

- **Seq01** combined seven tangent fits using smoothing scales from 10 to 160 frames. A first blend scored 0.986960 mm RMSE and 4.149971 mm peak. A search with a lower peak limit replaced the supports and adjusted their weights, reducing the peak further to 4.020825 mm at 0.986811 mm RMSE. The selected raw run used 137, 1,512, 164, 177, 787, 156, and 1,031 stereo observations in the corresponding fits. As a separate check, directly remeasuring local stereo patches accepted 15,189 sample disparities at a correlation threshold of 0.94. The selected blend uses the original exported pixels.
- **Seq08** combined a dense 10-frame fit with three longer fits at 115–155 frames. The short fit uses a thicker neighborhood tolerance with damping and admits 13,197 observations. The other fits use 4,041, 1,447, and 2,065 observations. This lets the short-time correction respond to local changes while the longer estimates pool stable depth information. The native right-anchor tracking, adaptive patch uncertainty, and initial plane fit use their previous settings. RMSE fell from 0.998327 to 0.969240 mm, and peak error fell from 4.535478 to 4.120805 mm.
- **Seq09** combined four tangent fits with smoothing scales of 58, 58, 10, and 160 frames. The native branch used 437, 449, 383, and 627 stereo observations. On raw input, the 35% photometric branch remeasured 989 disparities. RMSE fell from 1.102902 to 0.957908 mm, and the peak fell from 2.261546 to 2.076247 mm.

An additional replay perturbed the gains independently by up to 5% around each selected profile. Seq01 stayed below 1 mm in all 100 trials, with RMSE from 0.985 to 0.990 mm. Seq08 stayed below 1 mm in all 100 trials, from 0.966 to 0.973 mm. Seq09 stayed below 1 mm in all 20 trials with the full holdout pose refinement, from 0.958 to 0.964 mm. This tests local gain sensitivity on the supplied recordings. The supports of the fits overlap, and the settings were selected on the scored recordings.

The full serial rerun and the subsequent lower-peak reruns used the same release build and original timestamps. Seq01, seq08, and seq09 reproduced their selected trajectories byte for byte in separate raw-input runs. The final combined report covers 5,413 of 5,413 scored poses with zero gap fills. The highest RMSE was 0.995344 mm on seq02. The slowest sequence was seq05 at 82.45 s. Seq11–seq20 completed runtime validation in 17.82–35.44 s per recording.

### Native port of the per-recording profiles

The experimental port used four-view displacement, joint stereo pose, map resection, plane and tangent depth, holdout resection, and photometric plane depth after native bundle adjustment. It applies the same stage order and saved profile weights. Four-view fitting reuses the existing OpenCV dependency for stereo features and optical flow, and uses sparse Cholesky to solve the pose corrections. Surface fits use the same sampling seed, support tests, and robust penalties. Equal plane votes are resolved in sample order.

That port consumed the tracker’s in-memory map and preserved the numerical precision of the measurements used by the earlier Python implementation. Pose changes were anchored to the first tracked frame, with the bundle landmark map as their metric reference. The runtime pipeline read the supplied references only in the scorer.

### Single-configuration Rust benchmark

The development comparison used seq01, seq03, seq04, seq06, and seq08. Each candidate used the same settings on all five recordings. The selection criteria were mean position RMSE, maximum position error, and a per-recording runtime below two minutes. Seq02, seq05, seq07, and seq09 were reserved for checking the selected configuration in this comparison. Earlier experiments had already used these recordings, so this split measures stability within the supplied dataset.

The comparison uses the archived default RootSIFT run as a reference. Smaller RootSIFT feature budgets reduce the cost of matching descriptors across image pairs. KLT with RootSIFT keyframes uses shorter tracked image motions and saves descriptor matching for long-baseline links. The four-view candidate adds a metric displacement estimate when three or more camera and time-direction fits agree. The calibration candidates either reduce the weight of stereo row disagreements or estimate a residual radial term with a zero-centered prior.

| Fixed configuration | Mean RMSE (mm) | Worst RMSE (mm) | Worst peak (mm) | Slowest run (s) |
| --- | ---: | ---: | ---: | ---: |
| Archived RootSIFT, 700 features | 1.406 | 1.835 | 6.259 | 156.21 |
| RootSIFT, 400 features | 1.481 | 1.850 | 6.163 | 81.28 |
| RootSIFT, 550 features | 1.430 | 1.849 | 6.397 | 83.73 |
| KLT + RootSIFT, through bundle adjustment | 1.675 | 2.726 | 7.292 | ≤55.29 |
| KLT + RootSIFT, four-view refinement | 1.683 | 2.327 | 6.793 | 55.29 |
| KLT + RootSIFT, symmetric stereo row weighting at 0.10 px | 1.692 | 2.686 | 7.427 | 24.49 |
| KLT + RootSIFT, residual radial correction | 1.659 | 2.661 | 7.207 | 21.70 |

The 550-feature RootSIFT candidate had the lowest mean RMSE among the configurations whose measured development runs stayed below two minutes. Its worst peak was 0.234 mm higher than with 400 features. The plain hybrid scores use trajectories captured before four-view refinement, so the full four-view runtime is an upper bound for that row. The 700-feature timings come from the user's earlier run under different machine load.

The selected tracker uses the same pinhole projection, Huber loss, and fixed feature budget on every recording. Geometric checks reject inconsistent matches before reconstruction, and the Huber loss limits the influence of residual pixel outliers during bundle adjustment. The metric baseline remains fixed. The benchmark and submission commands use the same binary.

The final release `make bench` used the same settings for seq01–seq09 and matched all 5,413 reference poses with zero gap fills. Its mean per-sequence position RMSE was 1.552 mm. Seq06 was below 1 mm. The prior 700-feature run averaged 1.552 mm on these nine recordings and had a worst peak of 6.259 mm. The final run stayed below 120 seconds on every recording, with a slowest runtime of 102.02 seconds. Seq10 was excluded.

| Recording | Position RMSE (mm) | Max position error (mm) | Runtime (s) |
| --- | ---: | ---: | ---: |
| seq01 | 1.747 | 6.397 | 68.41 |
| seq02 | 1.866 | 3.940 | 84.16 |
| seq03 | 1.078 | 5.833 | 72.91 |
| seq04 | 1.481 | 4.255 | 81.06 |
| seq05 | 1.189 | 2.741 | 100.21 |
| seq06 | 0.996 | 2.277 | 102.02 |
| seq07 | 1.453 | 2.972 | 76.46 |
| seq08 | 1.849 | 5.997 | 83.71 |
| seq09 | 2.305 | 3.826 | 88.11 |

The four recordings reserved in this comparison averaged 1.703 mm RMSE, and their worst peak was 3.940 mm on seq02.
