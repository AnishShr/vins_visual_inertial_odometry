# Troubleshooting

### CMake: `Imported target "Boost::system" includes non-existent path "/include"`

catkin ran `/bin/cmake` instead of `/usr/bin/cmake`: `/bin` comes before `/usr/bin` in `PATH` (`which -a cmake` lists
`/bin/cmake` first). On Ubuntu 20.04 `/bin` is a link to `/usr/bin`, but CMake started as `/bin/cmake` takes `/` as its
prefix, finds Boost's (and OpenCV's, Ceres's) CMake files through `/lib` and computes their include folder as
`/include`. `setup_workspace.py build` puts `/usr/bin` first itself. By hand:

```bash
export PATH=/usr/bin:$PATH
cd catkin_ws && catkin clean -y && catkin build ov_msckf let_vins loop_fusion stereo_vio
```

`catkin clean` is needed once: the CMake cache keeps the wrong paths. For good, fix the line in `~/.bashrc` (or
`~/.profile`) that puts `/bin` first.

### `ROS_MASTER_URI ... is not this machine` (compare.launch)

On purpose: a replay must run on a roscore of its own, or the bag's `/tf`, `/clock` and odometry go onto the Jackal's
roscore. `export ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1` in that terminal.

### `Invalid <arg> tag: ... vio is not defined`

The launch didn't get `vio:=`. Write it exactly as `vio:=openvins` (`:=`, no spaces). A command split over lines with
`\` followed by a space loses everything after that line.

### LET-VINS stops at start with an ONNX Runtime CUDA error

LET-NET2 runs on the GPU by default (`let_device: "cuda"`), and a GPU library is missing:
`ldd onnxruntime-linux-x64-gpu-1.22.0/lib/libonnxruntime_providers_cuda.so | grep "not found"`. CUDA libraries:
`export LD_LIBRARY_PATH=/usr/local/cuda-12.4/lib64:$LD_LIBRARY_PATH`. cuDNN 9: `sudo apt install libcudnn9-cuda-12`.
Or run LET-NET2 on the CPU: `let_device: "cpu"` in `config/letvins.yaml`
([configuration.md](configuration.md#cpu-or-gpu-for-let-net2)).

### LET-VINS runs on the CPU, not the GPU

`let_device` is `"cpu"`: check `grep let_device data/runs/<run>/letvins.yaml`. A local edit of
`config/letvins.yaml` sets it; `git diff catkin_ws/src/stereo_vio/config/letvins.yaml` shows it.

### The ONNX Runtime download fails (404)

github.com/microsoft/onnxruntime answered 404 in 2026-11, so `setup.yaml` takes the same build from NuGet. If NuGet
fails too, put any ONNX Runtime 1.2x Linux GPU build (C/C++ library) in `onnxruntime-linux-x64-gpu-1.22.0/` with
`include/` and `lib/` ([installation.md](installation.md#5-onnx-runtime-with-gpu-support-onnxruntime)), or change
`onnxruntime:` in `setup.yaml`.

### `/usr/bin/env: 'python': No such file or directory`

`sudo apt install python-is-python3` (the scripts start with `#!/usr/bin/env python`).

### The estimate doesn't cover the whole bag (`cover` well under 100 %)

The estimator fell behind and the launch ended with the bag. Check the time per frame (usage.md, section 7). For
LET-VINS, use the GPU or more `let_threads`. Or replay at `rate:=0.5`. Keep the laptop on AC power: on battery it ran
about 1.5 times slower.

### rviz: `Fixed Frame [vio_odom] does not exist`, no map, the view doesn't follow the camera

Until the estimator's first estimate, nothing is in `vio_odom` yet. `vio_pose.py` puts `vio_odom` on `/tf_static`
with that first estimate, and the map appears up to a second after the first keyframe. If they never come:
- `rostopic hz /stereo_vio/odometry` (the estimate);
- `rostopic hz /let_vins_estimator/keyframe_point` (LET-VINS) or `/ov_msckf/loop_feats` (OpenVINS): the map's input.

The map shows but the view doesn't follow the camera: `vio_odom` isn't linked to the Jackal's tree, and `vio_pose`
warns `no tf base_link -> camera_link`. `rosrun tf tf_echo base_link camera_link` must answer (usage.md, section 1:
`mount:=`); then `rosrun tf tf_echo vio_odom camera_link` gives the estimate.

A camera panel stays black when its topic has no images. With `camera:=infra1` or `color`, the right camera panel
stays empty.

### `eval_runs.py`: `data/runs/<run>/trajectory.txt missing`

The run wasn't saved: runs write no files by default. Run it again with `save:=true run:=<run>`.

### `loops.txt` is empty

No place was recognised. A loop needs the robot back where it was before, facing the same way, after more than about
10 m of driving. Drive the same route twice in the same direction.

### `setup_workspace.py sources`: "patched with other patches" / "has local changes"

The patches changed (after a pull), or the submodule was edited. Reset it and apply them again:

```bash
git -C catkin_ws/src/LET-NET2 reset --hard && git -C catkin_ws/src/LET-NET2 clean -fdx
./setup_workspace.py --config setup.yaml sources build
```
