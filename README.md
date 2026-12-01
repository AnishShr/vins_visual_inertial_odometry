# vins_visual_inertial_odometry

Stereo visual-inertial odometry for a Clearpath Jackal with an Intel RealSense D435i, on ROS Noetic. It runs
**OpenVINS** or **LET-VINS** on the camera's two infrared images and its IMU, optionally with **loop closure and a
pose graph**. It publishes the camera's pose, both the raw estimate and the loop-corrected one, and it can replay
recorded bags and evaluate them against the Jackal's `/odometry/filtered`.

Everything is built and run natively on the Jackal laptop:

| | |
|---|---|
| OS | Ubuntu 20.04 |
| ROS | ROS Noetic |
| GPU | NVIDIA RTX 3080, CUDA 12.4 (cuDNN 9 for LET-NET2 on the GPU) |
| Robot | Clearpath Jackal: its PC runs the roscore and the RealSense driver; the Jackal laptop joins that roscore |
| Camera | Intel RealSense D435i: infra1 + infra2 640x480 at 30 Hz, IMU at 200 Hz, IR projector off |

## What it runs

| estimator | how it estimates | front ends (`front_end:=`) |
|---|---|---|
| `openvins` | [OpenVINS](https://github.com/rpng/open_vins) v2.7, stock: MSCKF filter | `klt` (default): KLT on the images; `let`: KLT on LET-NET2's feature maps |
| `letvins` | [LET-NET2](https://github.com/linyicheng1/LET-NET2)'s VINS-Fusion: sliding-window optimisation (local bundle adjustment of the last 10 keyframes, visual + IMU) | `let` (default): KLT on LET-NET2's feature maps; `klt`: plain VINS-Fusion |
| `loop:=true` | VINS-Fusion's `loop_fusion` behind either: place recognition (BRIEF + DBoW2), a geometric check (PnP), a 4-DoF pose graph (x, y, z, yaw) | |

LET-NET2 runs in ONNX Runtime on the GPU by default (`let_device: "cuda"` in `config/letvins.yaml`; `"cpu"` runs it
on the CPU; see [docs/configuration.md](docs/configuration.md)). The camera calibration comes from the camera itself (`camera_info`
and `/tf_static`, factory values), read when a run starts.

## Installation

On the Jackal laptop, with ROS Noetic installed. More detail: [docs/installation.md](docs/installation.md).

**1. Clone, with the submodules**

```bash
cd ~
git clone --recursive git@github.com:AnishShr/vins_visual_inertial_odometry.git
cd vins_visual_inertial_odometry
```

Without an SSH key for GitHub, clone `https://github.com/AnishShr/vins_visual_inertial_odometry.git` instead. Cloned
without `--recursive`: `git submodule update --init`.

**2. System and Python packages**

```bash
./setup_workspace.py --config setup.yaml check
python3 -m pip install --user -r requirements.txt
```

`check` prints the `sudo apt install ...` line for whatever is missing: run it, then `check` again until it passes. The
script itself needs `python3-yaml` (`sudo apt install python3-yaml` if it stops at `import yaml`). The pip packages
normally come with Noetic already, and then pip installs nothing.

**3. Set up and build everything**

```bash
./setup_workspace.py --config setup.yaml
```

It runs, in order:

- `check`;
- `sources`: applies the LET-VINS patches to the LET-NET2 submodule;
- `onnxruntime`: downloads ONNX Runtime 1.22.0 (GPU build) from NuGet;
- `build`: `catkin build` of `ov_msckf`, `let_vins`, `loop_fusion`, `stereo_vio`, which takes a few minutes.

At the end it says whether LET-NET2 can use the GPU. If you already have the ONNX Runtime 1.22.0 GPU folder (with
`include/` and `lib/`), copy it to `onnxruntime-linux-x64-gpu-1.22.0/` in the repository first to skip the 227 MB
download.

**4. GPU libraries for LET-NET2**

LET-NET2 runs on the GPU by default (`let_device: "cuda"`). If step 3 reported missing GPU libraries:

```bash
ldd onnxruntime-linux-x64-gpu-1.22.0/lib/libonnxruntime_providers_cuda.so | grep "not found"
```

- **`libcublas`, `libcudart`, `libcufft` or `libcurand` missing:** CUDA 12.4 isn't on the library path.

  ```bash
  echo 'export LD_LIBRARY_PATH=/usr/local/cuda-12.4/lib64:$LD_LIBRARY_PATH' >> ~/.bashrc && source ~/.bashrc
  ```

- **`libcudnn.so.9` missing:** install cuDNN 9.

  ```bash
  sudo apt install libcudnn9-cuda-12
  ```

  If apt can't find that package, add NVIDIA's CUDA repository first, then install it:

  ```bash
  wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/x86_64/cuda-keyring_1.1-1_all.deb
  sudo dpkg -i cuda-keyring_1.1-1_all.deb && sudo apt update && sudo apt install libcudnn9-cuda-12
  ```

Run the `ldd` line again: no output means the GPU is ready. To run LET-NET2 on the CPU instead, set
`let_device: "cpu"` in `catkin_ws/src/stereo_vio/config/letvins.yaml`.

**5. Source the workspace**

In every terminal, or once in `~/.bashrc`:

```bash
echo 'source ~/vins_visual_inertial_odometry/catkin_ws/devel/setup.bash' >> ~/.bashrc
```

**6. Test on a recorded bag**

In a new terminal, on a roscore of its own:

```bash
export ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1
rospack find stereo_vio
roslaunch stereo_vio compare.launch vio:=openvins bag:=/path/to/bag.bag                            # watch only, no files
roslaunch stereo_vio compare.launch vio:=openvins bag:=/path/to/bag.bag save:=true run:=ov_1             # OpenVINS, saved
roslaunch stereo_vio compare.launch vio:=letvins  bag:=/path/to/bag.bag save:=true run:=lv_1 loop:=true  # LET-VINS + loop closure, saved
rosrun stereo_vio eval_runs.py --config $(rospack find stereo_vio)/config/eval.yaml ov_1 lv_1 lv_1:trajectory_rect.txt
```

Runs write no files unless `save:=true`; `eval_runs.py` compares saved runs.

All the arguments of `compare.launch`: [Comparison against the Jackal's odometry](#comparison-against-the-jackals-odometry-bags).

With LET-NET2 on the GPU, the LET-VINS log shows `LET-NET2 model ... on cuda` and `nvidia-smi` lists
`let_vins_node`.

## Running the VIO (live, on the Jackal's roscore)

| launch file | estimator | loop closure |
|---|---|---|
| `openvins.launch` | OpenVINS | no |
| `openvins_loop.launch` | OpenVINS | yes |
| `letvins.launch` | LET-VINS (LET-NET2 on the GPU) | no |
| `letvins_loop.launch` | LET-VINS (LET-NET2 on the GPU) | yes |

**1. The camera: run `catkin_ws/src/stereo_vio/launch/realsense.launch` inside the Jackal** (on the Jackal PC, which
the camera is plugged into, not on the laptop). It starts the RealSense driver (infra1/2 640x480 at 30 Hz, IMU) and
switches the IR projector off through dynamic reconfigure. The Jackal PC doesn't build this repository: copy the file
there once (again after it changes). It needs only `realsense2_camera`, `dynamic_reconfigure` and `tf2_ros` on the
Jackal ([docs/usage.md](docs/usage.md#1-the-camera-on-the-jackal): arguments, the camera's mount).

```bash
scp catkin_ws/src/stereo_vio/launch/realsense.launch <user>@<Jackal IP>:~/     # from the laptop, once
ssh <user>@<Jackal IP>                                                         # then, inside the Jackal:
roslaunch ~/realsense.launch                                                    # leave it running
```

**2. The VIO, on the Jackal laptop:**

```bash
export ROS_MASTER_URI=http://<Jackal IP>:11311 ROS_IP=<Jackal laptop IP>
roslaunch stereo_vio letvins_loop.launch     # or openvins.launch, openvins_loop.launch, letvins.launch
```

They publish `camera_link`'s pose in `vio_odom` (pinned where `camera_link` started: x forward, z up):
`/stereo_vio/odometry` (raw VIO) and, with loop closure, `/stereo_vio/odometry_loop`, each with a `nav_msgs/Path`.
They also publish the visual map, `/stereo_vio/map` (and `/stereo_vio/map_loop`, corrected by the pose graph).

By default that is all a live run does: no recording, no plot window, no video, no files in `data/`. `save:=true`
keeps the run's files (trajectory, timing) in `data/runs/<run>`.

rviz opens with them (`rviz:=false` for none):
- the map and the camera's poses in `vio_odom`, following the camera;
- the Jackal's `/odometry/filtered` as a white path, starting on the VIO's pose (`odom_topic:=none` to leave it out);
- the left and right camera images;
- the tracking image with the keypoints. LET-VINS draws them on LET-NET2's feature maps, OpenVINS on the camera
  images.

See [docs/usage.md](docs/usage.md#the-live-view-rviz).

## Comparison against the Jackal's odometry (bags)

`compare.launch` runs either estimator, with or without loop closure, on a recorded bag (on a roscore of its own,
never the Jackal's), with the plot window against `/odometry/filtered`. It writes no files unless `save:=true`.
`eval_runs.py` compares saved runs with `/odometry/filtered`:

```bash
export ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1
roslaunch stereo_vio compare.launch vio:=openvins bag:=/path/to/bag.bag save:=true run:=ov_1
roslaunch stereo_vio compare.launch vio:=letvins  bag:=/path/to/bag.bag save:=true run:=lv_loop_1 loop:=true
rosrun stereo_vio eval_runs.py --config $(rospack find stereo_vio)/config/eval.yaml ov_1 lv_loop_1 lv_loop_1:trajectory_rect.txt
```

Every argument, with its default (`vio` has none; `run`'s is `vio`'s value, `front_end`'s depends on `vio`):

```bash
roslaunch stereo_vio compare.launch vio:=letvins run:=letvins bag:=/path/to/bag.bag save:=false \
  loop:=false camera:=stereo front_end:=let transport:=raw rate:=1.0 \
  plot:=true video:=false rviz:=false record:=false \
  odom_topic:=/odometry/filtered gnss_topic:=none data:=$HOME/vins_visual_inertial_odometry/data
```

| argument | default | what |
|---|---|---|
| `vio` | required | `letvins` or `openvins` |
| `run` | the `vio` value | the run's name: with `save`, its folder `data/runs/<run>`; a new name each saved run (an old one is overwritten) |
| `save` | `false` | `true`: write the run's files to `data/runs/<run>` (trajectory, odometry, config, timing), for `eval_runs.py`. `false`: no files (the estimator's config goes to `/tmp/stereo_vio/<run>`) |
| `bag` | `data/bags/vio_test_2.bag` | the bag to play |
| `loop` | `false` | `true`: loop closure + pose graph; with `save`, the loop-closed estimate goes to `trajectory_rect.txt` (evaluate it as `<run>:trajectory_rect.txt`) |
| `camera` | `stereo` | `stereo` (infra1/2 + IMU) or `infra1` (left infrared + IMU) |
| `front_end` | `let` (letvins), `klt` (openvins) | LET-VINS: `let` (LET-NET2) or `klt` (plain VINS-Fusion); OpenVINS: `klt` (stock) or `let` (on LET-NET2's maps) |
| `transport` | `raw` | `compressed` for a bag of the Jackal's JPEG topics (a `run.bag` recorded over Wi-Fi) |
| `rate` | `1.0` | playback rate; `0.5` if the estimator falls behind |
| `plot` | `true` | window: tracking image + top view of the estimate against the odometry |
| `video` | `false` | with `plot`: record that window to `view.mp4` (saves the run) |
| `rviz` | `false` | rviz: map, poses, camera and tracking images |
| `record` | `false` | rosbag the input and the estimate to `run.bag` (saves the run) |
| `odom_topic` | `/odometry/filtered` | the reference: drawn in the plot window and rviz (white path); with `save`, written to `odom.txt` (`none`: off) |
| `gnss_topic` | `none` | a `sensor_msgs/NavSatFix` topic; with `save`, written to `gnss.txt` |
| `data` | the repository's `data/` | where `runs/` go |

More: [docs/usage.md](docs/usage.md) (outputs, evaluation), [docs/configuration.md](docs/configuration.md) (the
settings files).

## Documentation

| | |
|---|---|
| [docs/installation.md](docs/installation.md) | system packages, Python packages, ONNX Runtime GPU (in general, and what was done on the Jackal laptop), building, updating |
| [docs/usage.md](docs/usage.md) | the camera on the Jackal, running live, published topics and frames, loop closure, recording bags, comparison against the odometry |
| [docs/configuration.md](docs/configuration.md) | CPU or GPU for LET-VINS, the config files, the launch arguments, calibration |
| [docs/troubleshooting.md](docs/troubleshooting.md) | known problems and their fixes |

## Repository layout

```
setup.yaml, setup_workspace.py      one-step setup: check | sources | onnxruntime | build (setup.yaml says what)
requirements.txt                    Python packages (pip)
catkin_ws/src/stereo_vio/           this project's ROS package
  launch/                           openvins.launch, openvins_loop.launch, letvins.launch, letvins_loop.launch (live),
                                    compare.launch (bags vs the odometry), realsense.launch (the camera: driver +
                                    dynamic reconfigure), include/ (the parts they share)
  config/                           letvins.yaml, openvins/, let_image.yaml, loop_fusion.yaml, pose_output.yaml, eval.yaml
  scripts/                          vio_start.py (config from the camera, then the estimator), vio_pose.py (published
                                    poses, tf), vio_map.py (the visual map), live_plot.py (compare.launch's window),
                                    eval_runs.py, pose_to_tum.py, navsat_to_txt.py
  rviz/view.rviz                    the view: map, poses, camera images, tracking image
  patches/                          changes to LET-NET2 (applied by setup_workspace.py sources)
  models/letnet2_desc.onnx          LET-NET2 as ONNX
catkin_ws/src/open_vins/            submodule: rpng/open_vins v2.7
catkin_ws/src/LET-NET2/             submodule: linyicheng1/LET-NET2 4713802
onnxruntime-linux-x64-gpu-1.22.0/   ONNX Runtime (downloaded by setup; not in git)
data/                               runs, evaluations, bags (not in git)
docs/
```

## Third-party code: git submodules

Existing repositories are added as **git submodules**, pinned at the commit that was tested, not copied in:

| submodule | upstream | pinned at |
|---|---|---|
| `catkin_ws/src/open_vins` | https://github.com/rpng/open_vins | `v2.7` (93adc24) |
| `catkin_ws/src/LET-NET2` | https://github.com/linyicheng1/LET-NET2 | `4713802` |

Changes to a submodule's code are kept as patches in `catkin_ws/src/stereo_vio/patches/` and applied by
`./setup_workspace.py --config setup.yaml sources`, which also marks the submodule as patched
(`.stereo_vio_patched`). The submodules have `ignore = dirty` in `.gitmodules`, so their patched files don't show up
in `git status`.

To add another existing repository, add it as a submodule in the same way:

```bash
git submodule add https://github.com/<owner>/<repo>.git catkin_ws/src/<repo>
git -C catkin_ws/src/<repo> checkout <tested tag or commit>
git config -f .gitmodules submodule.catkin_ws/src/<repo>.ignore dirty
git add .gitmodules catkin_ws/src/<repo>
```

Then list it under `sources:` in `setup.yaml` (with its patches, if it needs changes) and its packages under
`catkin.packages`.

After pulling this repository: `git submodule update --init`. If the patches changed, reset the patched submodule
and apply them again (`setup_workspace.py` tells you when):

```bash
git -C catkin_ws/src/LET-NET2 reset --hard && git -C catkin_ws/src/LET-NET2 clean -fdx
./setup_workspace.py --config setup.yaml sources build
```

## Status (2026-11-30)

| | |
|---|---|
| OpenVINS, stereo, bag replay on the Jackal laptop | runs in real time: 6.9 ms per frame. On a 97.5 m out-and-back drive (114 s), 1.0 m final error (1.0 %) and 1.78 m ATE against `/odometry/filtered`, both starting at the same pose |
| LET-VINS, stereo, bag replay on the Jackal laptop | builds and runs (LET-NET2 on the CPU); GPU setup done, not yet confirmed; not yet evaluated |
| Loop closure (`loop:=true`) | included for both estimators; not yet run on the Jackal laptop |
| Live (`openvins*.launch`, `letvins*.launch`, published poses) | not yet run |

Open question: on two bags, both estimators measured the drive about 7 % shorter than the Jackal's odometry. Drive a
tape-measured straight to tell which one is right.

## Licence

GPL-3.0, see [LICENSE](LICENSE). The patches in `catkin_ws/src/stereo_vio/patches/` change GPL-3.0 code
(VINS-Fusion, inside LET-NET2).

## Upstream projects and licences

- [OpenVINS](https://github.com/rpng/open_vins) (GPL-3.0)
- [LET-NET2](https://github.com/linyicheng1/LET-NET2) (MIT), which includes
  [VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion) (GPL-3.0)
- [ONNX Runtime](https://onnxruntime.ai) (MIT)
