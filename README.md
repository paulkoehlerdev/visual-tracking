# hackaTUM 2027 Rohde & Schwarz Challenge

## Jupyter notebooks

From the project directory, start JupyterLab with uv.

```sh
uv run jupyter lab
```

Choose the **Python 3 (ipykernel)** kernel to run cells in the project's `.venv`.

## SIFT matching

The matching cell in `scripts/feature_extraction.ipynb` checks both cameras up to 15 frames apart and compares every tenth left-camera frame for longer-range matches. It saves `data/features/seq01_sift_keyframe_matches.npz` for sequence 01.

To match every pair in the saved SIFT archive for sequence 01, run

```sh
uv run python -m scripts.sift_matching 1
```

FLANN checks every unique image pair within the recording, including cross-camera pairs at different timestamps. Matching uses only the saved SIFT descriptors, with a mutual nearest-neighbor check and a 0.8 Lowe ratio in both directions. The number of pairs grows quadratically with the number of images.

The command writes `data/features/seq01_sift_matches.npz`. Both archives store attempted pairs in `image_pairs`. Use `image_camera` and `image_frame_index` to look up each image ID. For pair `p`, slice `keypoint_indices` and `distances` from `pair_offsets[p]` to `pair_offsets[p + 1]`. Each keypoint index is local to its image, and each distance is the L2 distance between the matched descriptors. Pairs with zero matches have equal start and end offsets.

## Task 1 evaluation

The evaluation cells in `scripts/feature_extraction.ipynb` report mean position and orientation errors for any sequence with reference poses. To rank teams across seq11–seq20, supply a reference directory and one directory per team.

```sh
uv run python -m scripts.trajectory_evaluation /path/to/references /path/to/team-a /path/to/team-b
```

Each directory uses paths such as `seq11/trajectory.txt`. The command prints each team's valid recording count, overall errors in meters and degrees, and score on a scale from 0 to 1. A ranking with any valid submissions requires at least one valid team result for each recording to supply the missing-recording penalties. The distributed dataset includes reference trajectories for seq01–seq10.
