# Plane and disparity priors in bundle adjustment

The experimental BA factors and the comparison script are archived at `bd32b5e`. The retired experiment's reproduction commands below apply to that revision.

The reference configuration is the sub-millimeter worktree at `016ae83`. The experiment keeps its tracking settings, trajectory refinement profiles, and fixed-scale scorer. It adds two optional factors to the final native bundle adjustment after the existing outlier passes. Pose comparison uses the full pipeline, including the same downstream refinements.

## Objective

- `VT_BA_PLANE_SIGMA_M` adds a robust residual for the perpendicular distance from a landmark to an assigned plane, divided by the specified length scale. The pre-final bundle map supplies candidate planes. Membership is fixed for the final pass, and requires a track observed at least eight times over at least 15 frames. The plane detector checks that landmarks span a surface in two directions. The residual constrains depth along the surface normal and leaves motion within the plane to the image observations. The Huber loss limits the effect of landmarks whose membership is imperfect.
- `VT_BA_DISPARITY_SIGMA_PX` allows each supported landmark to fit a constant offset in its secondary-camera horizontal pixel prediction. It requires at least four stereo views over at least eight frames and applies a zero-centered Gaussian prior in pixels. This models a persistent localization error in the original reprojection residual. The global disparity calibration remains in the solve. The track bias is eliminated with its three point coordinates through the existing Schur complement, so the reduced camera system has the same dimensions.

The test uses a 2 mm plane scale and a 0.25 px disparity prior, with no retuning of the original sequence profiles. Leaving both settings unset uses the original three-variable landmark block.

For rectified stereo, depth is $Z=fB/d$ for focal length $f$, baseline $B$, and disparity $d$. At 1 m with this rig's roughly 370 px focal length and 50 mm baseline, a 0.25 px disparity error corresponds to roughly 14 mm of depth error before multi-view optimization. The bias parameter can absorb a persistent localization shift, but it can also explain residuals otherwise corrected by landmark depth or camera motion. The plane adds curvature to the objective along its normal. Its orientation and offset come from the same reconstruction, so it can also reinforce an existing geometric error.

## Measurements

- Camera position RMSE and peak use the supplied trajectory references and fixed-scale rigid alignment. Runtime includes the tracker and any enabled trajectory refinements. Seq10 is excluded.
- Held-out plane scatter measures the RMS perpendicular distance of matched test landmarks to planes fitted from separate training landmarks. Surface membership is fixed using proximity in the control map, which can favor the control. Each cloud gets its own plane fits on the same training tracks. The holdout applies to the evaluation fits, since both trackers still see all their usual observations.
- The reference-pose proxy triangulates each track from supplied camera poses and nominal left-camera calibration in two disjoint sets of 12-frame time blocks. Tracks need sufficient triangulation angle and close agreement between the two estimates. A rigid alignment fitted on one group of landmarks fixes the global coordinate frame. The metric reports median 3D distance on the other landmarks. It uses overlapping image measurements and inherits errors in the supplied poses and calibration. The dataset lacks independent 3D landmark ground truth.
- A point-cloud comparison requires the same exported observations and landmark order. Seq11–seq20 supply sensor data and can be checked for runtime and plane scatter. Their directories lack pose references.

## Synthetic check

The synthetic test renders 320 landmarks on two known planes in 16 stereo pairs, adds a persistent shift of up to 0.30 px to each track in the secondary camera, and adds deterministic pixel noise. With both factors enabled, point RMS against known coordinates went from 2.067 to 1.811 mm, pose-position RMS went from 0.130 to 0.163 mm, and the recovered track biases had 0.006 px RMS error. This check exercises the Schur elimination with known geometry and demonstrates that reducing landmark error can still change the camera solution adversely.

## Seq01 ablation

The fresh control reproduced the archived trajectory and point cloud byte for byte. Each row below uses the same seq01 profile from raw input.

| Final BA factors | Position RMSE (mm) | Max position error (mm) | Plane scatter RMS (mm) | Reference-pose proxy median (mm) | Runtime (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Control | 0.987 | 4.021 | 1.985 | 7.537 | 82.57 |
| Plane only | 1.769 | 5.867 | 2.251 | 7.438 | 103.09 |
| Disparity bias only | 1.262 | 3.884 | 2.231 | 7.338 | 68.89 |
| Both | 2.357 | 6.090 | 2.363 | 7.409 | 83.15 |

With both factors, the native BA pose RMSE was 1.522 mm and the full pipeline reached 2.357 mm. The archived control's native BA RMSE was 1.514 mm and its full pipeline reached 0.987 mm. The same downstream surface fits drew on 12,375 observations after the map changed, compared with 13,349 in the fresh control. That difference shows the downstream refinements depend on the BA result even when their settings are held fixed.

## Unscored recordings

Seq11–seq20 supplied all 6,017 timestamps and both runs produced a tracked pose for each one. Plane scatter fell on five recordings and rose on five. The BA plane detector found eligible surfaces on nine recordings. On seq19 it found none, so the candidate there used only the disparity bias.

| Seq | Runtime (s) | Plane scatter RMS (mm) | Test landmarks |
| --- | ---: | ---: | ---: |
| seq11 | 23.91 → 27.44 | 1.985 → 1.733 | 382 |
| seq12 | 19.97 → 69.70 | 2.057 → 1.921 | 486 |
| seq13 | 17.82 → 51.43 | 2.046 → 2.067 | 369 |
| seq14 | 17.83 → 34.07 | 2.080 → 1.886 | 396 |
| seq15 | 18.06 → 56.65 | 2.110 → 2.616 | 247 |
| seq16 | 18.29 → 39.51 | 1.895 → 1.894 | 388 |
| seq17 | 18.95 → 26.90 | 2.030 → 2.339 | 379 |
| seq18 | 19.42 → 24.78 | 1.951 → 2.322 | 452 |
| seq19 | 24.92 → 20.65 | 2.230 → 2.743 | 205 |
| seq20 | 35.44 → 20.36 | 2.062 → 1.803 | 437 |

## Reproduce

With the repository's native dependencies and Python packages loaded, run the original profile or either experiment using the same script. Sequence arguments following the results and data directories select a subset.

```sh
scripts/bench-submm.sh data/ba-control data/dataset_extracted
VT_BA_PLANE_SIGMA_M=.002 scripts/bench-submm.sh data/ba-planes data/dataset_extracted seq01
VT_BA_DISPARITY_SIGMA_PX=.25 scripts/bench-submm.sh data/ba-bias data/dataset_extracted seq01
VT_BA_PLANE_SIGMA_M=.002 VT_BA_DISPARITY_SIGMA_PX=.25 \
  scripts/bench-submm.sh data/ba-combined data/dataset_extracted
OPENBLAS_NUM_THREADS=1 python3 scripts/compare-ba-priors.py data/ba-control data/ba-combined
make bench 11-20 TRACK_FLAGS=--klt-rootsift OUT=data/ba-control-unlabeled
VT_BA_PLANE_SIGMA_M=.002 VT_BA_DISPARITY_SIGMA_PX=.25 \
  make bench 11-20 TRACK_FLAGS=--klt-rootsift OUT=data/ba-combined-unlabeled
OPENBLAS_NUM_THREADS=1 python3 scripts/compare-ba-priors.py data/ba-control-unlabeled data/ba-combined-unlabeled
```
