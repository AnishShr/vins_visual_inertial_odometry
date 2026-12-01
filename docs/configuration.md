# Configuration

Everything is set in files under `catkin_ws/src/stereo_vio/config/`, read again at each launch: edit, then launch
again (no rebuild). Each run's folder (`data/runs/<run>/`) keeps the config it actually used.

## CPU or GPU for LET-NET2

LET-NET2 is the network that LET-VINS tracks features on (and OpenVINS with `front_end:=let`). It runs in ONNX Runtime,
**on the GPU by default**; the rest of both estimators (tracking, optimisation, filter, loop closure) runs on the CPU.

| what | file | key | values |
|---|---|---|---|
| LET-VINS | `config/letvins.yaml` | `let_device` | `"cuda"` (default) or `"cpu"` |
| | | `let_threads` | ONNX Runtime CPU threads, for `"cpu"` (default 4; 0: all cores) |
| OpenVINS with `front_end:=let` | `config/let_image.yaml` | `device` | `cuda` (default) or `cpu` |
| | | `threads` | as `let_threads` |

**GPU (`cuda`)** needs ONNX Runtime's GPU build (installed by `setup_workspace.py onnxruntime`), the CUDA 12 runtime
libraries and cuDNN 9 ([installation.md](installation.md#5-onnx-runtime-with-gpu-support-onnxruntime)). Check:

```bash
ldd onnxruntime-linux-x64-gpu-1.22.0/lib/libonnxruntime_providers_cuda.so | grep "not found"   # no output: ready
./setup_workspace.py --config setup.yaml check                                               # says the same
```

If the CUDA libraries are installed but not found, add them in the terminal you launch from:
`export LD_LIBRARY_PATH=/usr/local/cuda-12.4/lib64:$LD_LIBRARY_PATH`. If one is still missing, LET-VINS stops at start
with an ONNX Runtime error naming it. It does not fall back to the CPU by itself.

To confirm a run used the GPU:

- the log line `LET-NET2 model ... on cuda`;
- `grep let_device data/runs/<run>/letvins.yaml`;
- `nvidia-smi` lists `let_vins_node`.

**CPU (`cpu`)**, e.g. on a machine without the GPU libraries:

```bash
sed -i 's/^let_device: "cuda"/let_device: "cpu"/' catkin_ws/src/stereo_vio/config/letvins.yaml
```

Then raise `let_threads` if needed (e.g. 6 or 8, not all cores: the tracker and the optimisation need some) and compare
the time per frame of two runs (`letvins_timing.txt`, column `front_end_ms`). At 30 Hz a frame must take well under
33 ms on average, or LET-VINS falls behind.

## Config files

| file | what |
|---|---|
| `letvins.yaml` | LET-VINS: features (`max_cnt`, `min_dist`, `detector`), LET-NET2 (`let_device`: `cuda` / `cpu`, `let_threads`), the tracking image (`draw_on`: `let`, on LET-NET2's maps / `image`), solver, IMU noise, `td` |
| `openvins/estimator_config.yaml` | OpenVINS: features (`num_pts`, `fast_threshold`), zero-velocity updates, initialisation, `timeshift_cam_imu`; the `stereo_vio` lines differ from OpenVINS's D455 config |
| `openvins/kalibr_imu_chain.yaml` | OpenVINS's IMU noise |
| `let_image.yaml` | LET-NET2's images for OpenVINS (`front_end:=let`): `device`, `threads`, `output` |
| `loop_fusion.yaml` | loop closure (`*_loop.launch`, `compare.launch loop:=true`): `keyframe_distance`, `save_image` |
| `pose_output.yaml` | what is published: the poses (`body_frame`: `camera_link` or `base_link`, `world_frame`, topics incl. the odometry reference's, `path_spacing`), the tf frames (`tf_parent`: where `vio_odom` joins the Jackal's tree, `estimator_frame`, `tf_period`) and the map (topics, `map_period`, `map_max_range`, `map_voxel`) |
| `eval.yaml` | `eval_runs.py`: reference, alignment, errors, `save`, figure |

The keys that come from the camera (image topics, sizes, intrinsics, camera-IMU extrinsics) are written by
`vio_start.py` into the run's config. `letvins.yaml` and `openvins/` must not set them; `vio_start.py` stops if they do.

## Calibration

The calibration is the camera's factory calibration, read when a run starts: intrinsics from `camera_info`, the
camera-IMU extrinsics from `/tf_static` (live from the driver, or from the bag). It stays fixed during the run (no
online calibration: `estimate_extrinsic: 0`, `estimate_td: 0`, `calib_cam_*: false`).

The time offset between the images and the IMU is fixed too, at 0: `td` in `letvins.yaml` and `timeshift_cam_imu` in
`openvins/estimator_config.yaml`. Both use image clock + td = IMU clock.

## Launch arguments

### Live: `openvins.launch`, `openvins_loop.launch`, `letvins.launch`, `letvins_loop.launch`

The estimator and loop closure are fixed by the file; the rest can be changed:

| arg | default | |
|---|---|---|
| `run` | the launch file's name | the run's name: its folder, `data/runs/<run>` with `save` (overwritten at each start) |
| `camera` | `stereo` | `stereo` (infra1/2 + IMU), `infra1` (left infrared + IMU), `color` (colour + IMU) |
| `front_end` | `klt` (OpenVINS), `let` (LET-VINS) | see the README |
| `transport` | `raw` | `raw`: a cable to the Jackal; `compressed`: the Jackal's JPEG topics over Wi-Fi |
| `rviz` | `true` | rviz: map, poses, camera and tracking images ([usage.md](usage.md#the-live-view-rviz)); `false` without a display |
| `save` | `false` | `true`: keep the run's files in `data/runs/<run>` (config, trajectory, timing). `false`: no files there; the estimator's config goes to `/tmp/stereo_vio/<run>` |
| `record` | `false` | rosbag the input and the estimate to `run.bag` (saves the run) |
| `odom_topic` | `/odometry/filtered` | the robot's odometry: drawn in rviz next to the VIO (`/stereo_vio/path_reference`); with `save`, also written to `odom.txt`; `none`: off |

### The camera: `realsense.launch`

`color` (default `false`), `infra`, `fps`, `emitter` (the IR projector, by dynamic reconfigure), `jpeg_quality`,
`mount`: the table in
[usage.md](usage.md#1-the-camera-on-the-jackal).

### Comparison on a bag: `compare.launch`

| arg | default | |
|---|---|---|
| `vio` | required | `letvins` or `openvins` |
| `run` | the estimator's name | the run's name: with `save`, its folder `data/runs/<run>` (a new name each run) |
| `save` | `false` | `true`: write the run's files to `data/runs/<run>` (for `eval_runs.py`); `false`: none (the config goes to `/tmp/stereo_vio/<run>`) |
| `bag` | `data/bags/vio_test_2.bag` | the bag |
| `loop` | `false` | loop closure + pose graph |
| `camera` | `stereo` | `stereo` (infra1/2 + IMU), `infra1` (left infrared + IMU) |
| `front_end` | `let` (letvins), `klt` (openvins) | see the README |
| `rate` | `1.0` | playback rate (`0.5` if the estimator falls behind) |
| `plot` / `video` | `true` / `false` | live window / record it to `view.mp4` (saves the run) |
| `record` | `false` | rosbag the input and the estimate to `run.bag` (saves the run) |
| `rviz` | `false` | the rviz view, as live |
| `odom_topic` | `/odometry/filtered` | the reference: the plot's and rviz's, and `odom.txt` with `save` (`none`: off) |
| `gnss_topic` | `none` | a `sensor_msgs/NavSatFix` topic for `gnss.txt` (with `save`) |
| `transport` | `raw` | `compressed` for a bag of the Jackal's JPEG topics |
| `data` | the repository's `data/` | where `runs/` go |
