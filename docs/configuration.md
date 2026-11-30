# Configuration

Everything is set in files under `catkin_ws/src/jackal_vio/config/`, read again at each launch: edit, then launch
again (no rebuild). Each run's folder (`data/runs/<run>/`) keeps the config it actually used.

## CPU or GPU for LET-NET2

LET-NET2 is the network that LET-VINS tracks features on (and OpenVINS with `front_end:=let`). It runs in ONNX Runtime,
on the CPU or on the GPU; the rest of both estimators (tracking, optimisation, filter, loop closure) runs on the CPU.

| what | file | key | values |
|---|---|---|---|
| LET-VINS | `config/letvins.yaml` | `let_device` | `"cpu"` (default) or `"cuda"` |
| | | `let_threads` | ONNX Runtime CPU threads (default 4; 0: all cores) |
| OpenVINS with `front_end:=let` | `config/let_image.yaml` | `device` | `cpu` (default) or `cuda` |
| | | `threads` | as `let_threads` |

**GPU (`cuda`)** needs ONNX Runtime's GPU build (installed by `setup_workspace.py onnxruntime`), the CUDA 12 runtime
libraries and cuDNN 9 ([installation.md](installation.md#5-onnx-runtime-with-gpu-support-onnxruntime)). Before
switching:

```bash
ldd onnxruntime-linux-x64-gpu-1.22.0/lib/libonnxruntime_providers_cuda.so | grep "not found"   # no output: ready
./setup_workspace.py --config setup.yaml check                                               # says the same
```

If the CUDA libraries are installed but not found, add them in the terminal you launch from:
`export LD_LIBRARY_PATH=/usr/local/cuda-12.4/lib64:$LD_LIBRARY_PATH`. If one is still missing, the estimator stops at
start with an ONNX Runtime error naming it. It does not fall back to the CPU without saying so.

To switch to the GPU:

```bash
sed -i 's/^let_device: "cpu"/let_device: "cuda"/' catkin_ws/src/jackal_vio/config/letvins.yaml
```

To confirm a run used it:

- the log line `LET-NET2 model ... on cuda`;
- `grep let_device data/runs/<run>/letvins.yaml`;
- `nvidia-smi` lists `let_vins_node`.

**CPU (`cpu`)**: raise `let_threads` (e.g. 6 or 8, not all cores: the tracker and the optimisation need some) and
compare the time per frame of two runs (`letvins_timing.txt`, column `front_end_ms`). At 30 Hz a frame must take well
under 33 ms on average, or LET-VINS falls behind.

## Config files

| file | what |
|---|---|
| `letvins.yaml` | LET-VINS: features (`max_cnt`, `min_dist`, `detector`), LET-NET2 (`let_device`, `let_threads`), solver, IMU noise, `td` |
| `openvins/estimator_config.yaml` | OpenVINS: features (`num_pts`, `fast_threshold`), zero-velocity updates, initialisation, `timeshift_cam_imu`; the `jackal_vio` lines differ from OpenVINS's D455 config |
| `openvins/kalibr_imu_chain.yaml` | OpenVINS's IMU noise |
| `let_image.yaml` | LET-NET2's images for OpenVINS (`front_end:=let`): `device`, `threads`, `output` |
| `loop_fusion.yaml` | loop closure (`loop:=true`): `keyframe_distance`, `save_image` |
| `pose_output.yaml` | the published poses: `body_frame` (`camera_link` or `base_link`), `world_frame`, topics, `path_spacing` |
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

### `replay.launch` (bags)

| arg | default | |
|---|---|---|
| `vio` | required | `letvins` or `openvins` |
| `run` | required | the run's folder, `data/runs/<run>`; a new name each run |
| `bag` | `data/bags/vio_test_2.bag` | the bag |
| `camera` | `stereo` | `stereo` (infra1/2 + IMU), `infra1` (left infrared + IMU) |
| `front_end` | `let` (letvins), `klt` (openvins) | see the README |
| `loop` | `false` | loop closure + pose graph |
| `rate` | `1.0` | playback rate (`0.5` if the estimator falls behind) |
| `plot` / `video` | `true` / `false` | live window / record it to `view.mp4` |
| `record` | `false` | rosbag the input and the estimate to `run.bag` |
| `rviz` | `false` | the estimator's rviz view |
| `odom_topic` | `/odometry/filtered` | the reference, `odom.txt` (`none`: off) |
| `gnss_topic` | `none` | a `sensor_msgs/NavSatFix` topic for `gnss.txt` |
| `transport` | `raw` | `compressed` for a bag of the Jackal's JPEG topics |
| `data` | the repository's `data/` | where `runs/` go |

### `vio.launch` (live)

As `replay.launch` (no `bag`, `rate`), with live defaults:

| arg | default |
|---|---|
| `run` | `live` (overwritten at each start) |
| `loop` | `true` |
| `plot`, `video`, `record`, `rviz` | `false` |
| `odom_topic`, `gnss_topic` | `none` |
| `transport` | `raw` (a cable to the Jackal); `compressed` over Wi-Fi |
| `mocap_server`, `mocap_body` | `""`, `jackal`: VRPN ground truth (needs `ros-noetic-vrpn-client-ros`) |
