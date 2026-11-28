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
