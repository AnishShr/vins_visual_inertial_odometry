# CLAUDE.md

Stereo visual-inertial odometry for a Clearpath Jackal with a RealSense D435i: OpenVINS or LET-VINS (LET-NET2 +
VINS-Fusion), optional loop closure (VINS-Fusion's `loop_fusion`, 4-DoF pose graph), bag replay + evaluation against
`/odometry/filtered`, and live pose publishing. User-facing docs: `README.md` and `docs/`.

## Platform: native only

Ubuntu 20.04, ROS Noetic, CUDA 12.4, NVIDIA RTX 3080 (the Jackal laptop). The Jackal PC runs the roscore and the
RealSense driver. Docs and code comments describe native builds on this platform only: no containers, no other ROS
distributions or machines.

## Layout

- `catkin_ws/src/stereo_vio/`: this project's ROS package (launch/, config/, scripts/, patches/, models/, rviz/).
- `catkin_ws/src/open_vins`, `catkin_ws/src/LET-NET2`: **git submodules**, pinned at tested commits (v2.7, 4713802).
- `setup.yaml` + `setup_workspace.py`: `check | sources | onnxruntime | build`, `--dry-run`.
- `data/` (runs, evaluations, bags) and `onnxruntime-linux-x64-gpu-1.22.0/` are not in git.

## Conventions

- **Existing repositories are added as git submodules**, never copied in: pin the tested commit, set
  `ignore = dirty` in `.gitmodules`, list it under `sources:` in `setup.yaml`. Changes to a submodule are patches in
  `catkin_ws/src/stereo_vio/patches/`, applied in order by `setup_workspace.py sources`. When a patch changes, check
  that the series still applies to a clean upstream checkout and reproduces the intended tree.
- **Settings live in YAML** (`config/*.yaml`, `setup.yaml`), every key required, no defaults in code. Scripts take
  `--config` and have `--dry-run`. Running things is done with launch files and launch args, not shell scripts.
- Calibration is static: factory `camera_info` + `/tf_static`, read at run start; no online extrinsics/td/intrinsics.
- Python 3 (Noetic); scripts start with `#!/usr/bin/env python` (needs `python-is-python3`).
- Live: `openvins.launch`, `openvins_loop.launch`, `letvins.launch`, `letvins_loop.launch` (Jackal's roscore). Comparison on
  bags: `compare.launch vio:= loop:=` (own roscore; it refuses otherwise) + `eval_runs.py`. Shared parts: `launch/include/`.
  Camera: `realsense.launch` (realsense2_camera + dynparam projector off), separate, on the machine with the camera
  (the Jackal PC: copied there, it needs only realsense2_camera, dynamic_reconfigure, tf2_ros).
- Published poses: `camera_link` (`body_frame` in `config/pose_output.yaml`) in `vio_odom`, pinned at camera_link's
  first pose (x forward, z up). TF: one tree, the VIO's frames below the Jackal's (`base_link -> vio_odom`, placed so
  camera_link sits on the raw estimate as seen from vio_odom; `vio_odom -> vio_world` static anchor); never a new
  parent for a Jackal frame (`odom` stays a root; the Jackal's bags show no odom tf at all, tf_check / vio_test_2).
  The estimators' own TF is off (OpenVINS params; LET-VINS /tf remapped). `vio_map.py`: the visual map from the
  keyframe points (+ pose-graph-corrected with loop closure). `odom_topic` (default `/odometry/filtered`, live and
  bags) is also published as `/stereo_vio/path_reference` (camera_link; its first message after the VIO's start is put
  on the VIO's pose at that stamp) for rviz. The evaluation compares `base_link` (via `/tf_static`)
  with the odometry, start-aligned, horizontal errors.
- No files by default, live and on bags (`save:=false`: the estimator's config and camera_frames.yaml go to
  `/tmp/stereo_vio/<run>`; the C++ nodes' own vio.csv / loop_fusion results land there too). `save:=true`, or
  `record:=true` / `video:=true` (bags), write `data/runs/<run>`; `eval_runs.py` needs saved runs.
- Views: live = rviz (`rviz/view.rviz`, image topics `/stereo_vio/view/*` remapped in `launch/include/input.launch`);
  `compare.launch` = `live_plot.py` (matplotlib, vs the odometry, `view.mp4`).
- Plots: reference thick solid black; estimators thin, in yellow, blue, red, pink, brown (`eval.yaml` `colors`).
- Changing behaviour means updating `README.md` / `docs/` in the same change.

## Working with the user

- Don't launch roscore, bags, nodes or long builds yourself: give the commands; the user runs them on the Jackal
  laptop and reports back. Read-only checks (reading code, `xmllint` on launch files, `python3 -m py_compile`,
  `--dry-run`) are fine.
- No synthetic data or throwaway test runs: analyse the real bags and run folders the user provides.
- Commit or push only when asked.

## Checks without ROS

```bash
xmllint --noout catkin_ws/src/stereo_vio/launch/*.launch
for f in catkin_ws/src/stereo_vio/scripts/*.py setup_workspace.py; do python3 -m py_compile $f; done
./setup_workspace.py --config setup.yaml --dry-run sources onnxruntime build
```

## Build and run (on the Jackal laptop)

```bash
./setup_workspace.py --config setup.yaml                 # or a step: check | sources | onnxruntime | build
source catkin_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1   # replays
roslaunch stereo_vio compare.launch vio:=openvins bag:=<bag> save:=true run:=<name> [loop:=true]
rosrun stereo_vio eval_runs.py --config $(rospack find stereo_vio)/config/eval.yaml <name> [<name>:trajectory_rect.txt]
roslaunch stereo_vio letvins_loop.launch                 # live, ROS_MASTER_URI = the Jackal (or openvins*, letvins)
```

Build pitfall: catkin must run `/usr/bin/cmake`, not `/bin/cmake` (Boost `/include` error); `setup_workspace.py`
puts `/usr/bin` first in `PATH`. LET-NET2's device: `let_device` in `config/letvins.yaml` (`cuda`, the default | `cpu`).
