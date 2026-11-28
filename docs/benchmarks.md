# Recording benchmarks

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
