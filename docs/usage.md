# Usage

Two machines take part:

| machine | runs |
|---|---|
| Jackal PC | the roscore, the Jackal's drivers (`/odometry/filtered`, `/tf`), the RealSense driver |
| Jackal laptop (Ubuntu 20.04, ROS Noetic, RTX 3080) | this repository: the estimators, loop closure, the published poses |

In every terminal on the Jackal laptop:

```bash
source /opt/ros/noetic/setup.bash
source ~/vins_visual_inertial_odometry/catkin_ws/devel/setup.bash
```

## 1. The camera on the Jackal

The estimators need both infrared images at 640x480 and 30 Hz, the IMU at 200 Hz (gyro and accelerometer united into
`/camera/imu`), their `camera_info` and the camera's `/tf_static`. The IR projector must be off, or its dot pattern is
tracked as features.

With this repository's camera launch (`catkin_ws/src/jackal_vio/jackal/rs_vio.launch`, copied to the Jackal):

```bash
roslaunch ~/rs_vio.launch enable_color:=false     # on the Jackal: infra1/2 + IMU, projector off
```

Or with realsense2_camera's own launch, as the recorded bags were made:

```bash
roslaunch realsense2_camera rs_camera.launch \
  enable_color:=false enable_depth:=false \
  enable_infra1:=true enable_infra2:=true infra_width:=640 infra_height:=480 infra_fps:=30 \
  enable_gyro:=true enable_accel:=true gyro_fps:=200 accel_fps:=250 \
  unite_imu_method:=linear_interpolation enable_sync:=true
rosrun dynamic_reconfigure dynparam set /camera/stereo_module emitter_enabled 0      # projector off
```

The camera must hang off the robot's TF tree (`rosrun tf tf_echo base_link camera_link` answers), so that
`camera_link` (and `base_link`, for the published poses) can be looked up.

## 2. Recording a bag

On the Jackal laptop, with `ROS_MASTER_URI` set to the Jackal (as for a live run):

```bash
rosbag record -O ~/vio_test.bag \
  /camera/infra1/image_rect_raw /camera/infra1/camera_info \
  /camera/infra2/image_rect_raw /camera/infra2/camera_info \
  /camera/imu /camera/accel/imu_info /camera/gyro/imu_info \
  /odometry/filtered /jackal_velocity_controller/odom /imu/data \
  /tf /tf_static
```

Raw stereo at 30 Hz is about 150 Mbit/s: use a cable between the Jackal and the laptop, not the Wi-Fi. Start with
the robot standing still for a few seconds.

## 3. Replaying a bag

A replay needs a roscore of its own: it publishes the bag's `/tf`, `/clock` and odometry, which must never reach the
Jackal's roscore. `replay.launch` stops unless `ROS_MASTER_URI` is this machine.

```bash
export ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1
roslaunch jackal_vio replay.launch vio:=openvins run:=ov_test bag:=/home/ims/vio_test.bag
roslaunch jackal_vio replay.launch vio:=letvins  run:=lv_test bag:=/home/ims/vio_test.bag
```

- `vio:=` (`openvins` or `letvins`) and `run:=` (the run's folder, `data/runs/<run>`, a new name each time) are
  required. Write them exactly so: `name:=value`, no spaces.
- The launch starts its own roscore, plays the bag (after 5 s) and ends when the bag ends.
- A window shows the tracking image next to a top view of the estimate against `/odometry/filtered` (`plot:=false` to
  skip it).
- Start the bag with the robot standing still for a few seconds: OpenVINS initialises then (static initialisation,
  with zero-velocity updates while the robot stands). The line under the evaluation table says when each estimator
  started.
- An estimator that falls behind loses the rest of the bag when the launch ends. The evaluation's `cover` column
  shows it. Use the GPU for LET-NET2, or replay slower (`rate:=0.5`).

All the arguments are in [configuration.md](configuration.md#launch-arguments).

## 4. Evaluating against the Jackal's odometry

```bash
rosrun jackal_vio eval_runs.py --config $(rospack find jackal_vio)/config/eval.yaml ov_test lv_test
rosrun jackal_vio eval_runs.py --config $(rospack find jackal_vio)/config/eval.yaml --save ov_test lv_test   # also save
```

It prints a table and shows a figure (top view, the odometry thick black; ATE bars). With `--save` (or `save: true`
in `config/eval.yaml`) it also writes `data/eval/eval_<date>.png` and `.txt`; by default it writes nothing.

How the tracks are compared (`align.method: start`): the odometry's first pose is the origin, x its forward
direction. Each estimate is placed on the odometry's pose at its own first time stamp and turned about z only.
Nothing is fitted, so the error is the drift since the start. The line under the table says when each estimate
started (`1 at +4.3 s`); if the robot stood still until then, both start at (0, 0).

| column | |
|---|---|
| `ATE_rmse`, `mean`, `max` | horizontal position error against the odometry [m] |
| `final`, `drift_%` | the error at the end, and as a share of the odometry's path length |
| `length_m` | the odometry's path length |
| `scale` | a Sim3 fit's scale (a scale error shows here) |
| `cover` | the share of the odometry's time span the estimate covers |
| `closure` | first to last position of the estimate: its own error when the drive ends on its start mark |

`/odometry/filtered` (wheels + the Jackal's IMU) drifts too, especially in heading. It is a reference, not ground
truth.

## 5. Loop closure and the pose graph

```bash
roslaunch jackal_vio replay.launch vio:=letvins  run:=lv_loop bag:=<bag> loop:=true
roslaunch jackal_vio replay.launch vio:=openvins run:=ov_loop bag:=<bag> loop:=true
rosrun jackal_vio eval_runs.py --config $(rospack find jackal_vio)/config/eval.yaml \
  lv_loop lv_loop:trajectory_rect.txt ov_loop ov_loop:trajectory_rect.txt
cat data/runs/lv_loop/loops.txt                  # the loops it accepted (empty: none)
```

`loop_fusion` runs next to the estimator. It recognises a place it has seen before (BRIEF + DBoW2 on infra1's images),
checks the match geometrically (PnP on the estimator's 3D points), and optimises a pose graph over x, y, z and yaw
(roll and pitch don't drift: the IMU sees gravity). Nothing is fed back into the estimator.

- A loop needs the robot back at a place **facing the same way**, after more than about 10 m of driving (the search
  skips the newest 50 keyframes, 0.2 m apart). Drive laps of the same route in the same direction.
- It corrects drift where loops close, not a scale error spread over the whole path.
- The corrected track jumps when a loop closes. `trajectory_rect.txt` is the loop-corrected estimate next to the raw
  `trajectory.txt`. When the launch ends, `loop_fusion` also writes `loops.txt`, `trajectory_keyframes.txt` /
  `trajectory_loop.txt` (the keyframes before / after the last optimisation) and `map_vio.ply` / `map_loop.ply`.

## 6. Running live

The Jackal laptop joins the Jackal's roscore. Before the first run, sync the laptop's clock to the Jackal's with
chrony: the poses carry the Jackal's camera time stamps (the laptop's clock was 6.2 s off once).

```bash
export ROS_MASTER_URI=http://<Jackal IP>:11311 ROS_IP=<Jackal laptop IP>
roslaunch jackal_vio vio.launch vio:=letvins                 # loop closure on by default; loop:=false to skip it
roslaunch jackal_vio vio.launch vio:=openvins
```

Start with the robot standing still. There is no reference or ground truth, nothing is recorded and no window opens.
`data/runs/live` (overwritten at each start) holds the run's config, trajectory and timing. To record a run for
evaluating later: `run:=<name> odom_topic:=/odometry/filtered record:=true`.

### Published poses

`vio_pose.py` (`config/pose_output.yaml`) publishes the pose of **`camera_link`** (the RealSense, at its left infrared
lens, x forward, z up) in the frame **`vio_odom`**: z up along gravity, the origin at the camera's first estimated
pose, x along its heading then.

| topic | type | what |
|---|---|---|
| `/jackal_vio/odometry` | `nav_msgs/Odometry` | the estimator's own estimate (raw VIO) |
| `/jackal_vio/path` | `nav_msgs/Path` | the same, a pose every 0.1 m |
| `/jackal_vio/odometry_loop` | `nav_msgs/Odometry` | with loop closure (`loop:=true`) |
| `/jackal_vio/path_loop` | `nav_msgs/Path` | the same, a pose every 0.1 m |

- Both tracks start together at (0, 0, 0) and part only where a loop closes.
- Only the pose is filled in (no twist, zero covariance).
- OpenVINS's track comes at the IMU rate (about 200 Hz), LET-VINS's once per processed camera frame.
- `body_frame: base_link` in `config/pose_output.yaml` publishes the robot's pose instead.
- No TF is broadcast: `camera_link` already has a parent (the Jackal's `odom -> base_link -> ... -> camera_link`). In
  rviz, set the fixed frame to `vio_odom`.

Check from any machine on the Jackal's roscore:

```bash
rostopic hz /jackal_vio/odometry
rostopic echo -n 1 /jackal_vio/odometry_loop
```

Underneath, the estimators publish the IMU's pose (`camera_imu_optical_frame`) in a world frame of their own:
OpenVINS on `/ov_msckf/odomimu` (frame `global`), LET-VINS on `/let_vins_estimator/odometry` (frame `world`), and
`loop_fusion` on `/loop_fusion/odometry_rect`.

## 7. What a run writes (`data/runs/<run>/`)

| file | |
|---|---|
| `trajectory.txt` | the estimate (TUM: time x y z qx qy qz qw; the IMU's pose in the estimator's world frame) |
| `trajectory_rect.txt` | with `loop:=true`: the loop-corrected estimate |
| `odom.txt` | the reference (`odom_topic`), for the evaluation |
| `camera_frames.yaml` | the IMU's pose on the robot (from `/tf_static`), for the evaluation |
| `letvins.yaml` (+ `_cam0/1.yaml`), `openvins/` | the estimator's config as used (calibration from the camera + `config/`) |
| `letvins_timing.txt`, `openvins_timing.txt` | time per frame |
| `loop_fusion.yaml`, `loops.txt`, `map_*.ply`, `trajectory_keyframes.txt`, `trajectory_loop.txt` | with `loop:=true` |
| `view.mp4` | with `plot:=true video:=true` |
| `run.bag` | with `record:=true` |

Time per frame, e.g. for LET-VINS (must stay well under 33 ms at 30 Hz):

```bash
awk 'NR>1{s+=$4;n++;if($4>m)m=$4} END{printf "front end %.1f ms mean, %.1f max\n",s/n,m}' data/runs/lv_test/letvins_timing.txt
awk -F, 'NR>1{s+=$8;n++} END{printf "OpenVINS %.1f ms mean\n",s/n*1000}' data/runs/ov_test/openvins_timing.txt
```
