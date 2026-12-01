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

The launch files:

| launch file | runs |
|---|---|
| `openvins.launch` | OpenVINS, live |
| `openvins_loop.launch` | OpenVINS + loop closure, live |
| `letvins.launch` | LET-VINS, live (LET-NET2 on the GPU) |
| `letvins_loop.launch` | LET-VINS + loop closure, live (LET-NET2 on the GPU) |
| `compare.launch` | either estimator, with or without loop closure, on a recorded bag, next to the Jackal's odometry (section 5) |
| `realsense.launch` | the camera: the RealSense driver and its dynamic reconfigure (IR projector off), on the machine the camera is plugged into (section 1) |

`launch/include/` holds the parts they share; those aren't started directly.

## 1. The camera on the Jackal

The estimators need both infrared images at 640x480 and 30 Hz, the IMU at 200 Hz (gyro and accelerometer united into
`/camera/imu`), their `camera_info` and the camera's `/tf_static`. The IR projector must be off, or its dot pattern is
tracked as features.

`realsense.launch` starts the driver (realsense2_camera) with these streams and then sets the projector off through
dynamic reconfigure. It is separate from the VIO launches: run it on the machine the camera is plugged into (the
Jackal PC), before the VIO, and leave it running across VIO runs.

```bash
roslaunch stereo_vio realsense.launch           # infra1/2 + IMU, projector off (where this package is built)
```

The Jackal PC doesn't build this repository. Copy the file there; it needs only `realsense2_camera`,
`dynamic_reconfigure` and `tf2_ros`:

```bash
scp catkin_ws/src/stereo_vio/launch/realsense.launch <user>@<Jackal IP>:~/
ssh <user>@<Jackal IP> 'roslaunch ~/realsense.launch'
```

| arg | default | |
|---|---|---|
| `color` | `false` | `true`: the colour image too (for the VIO's `camera:=color`) |
| `infra` | `true` | both infrared images (for `camera:=stereo` or `infra1`) |
| `fps` | `30` | the images' frame rate |
| `emitter` | `0` | the IR projector, set by dynamic reconfigure (`/camera/stereo_module emitter_enabled`): `0` off, `1` on |
| `jpeg_quality` | `80` | JPEG quality of the `.../compressed` topics (`transport:=compressed`) |
| `mount` | `""` | `"x y z yaw pitch roll"` of `camera_link` in `base_link`, published if given (see below) |

Images 640x480, IMU united into `/camera/imu` (gyro 200 Hz, accelerometer 250 Hz, `linear_interpolation`), depth off,
as the recorded bags were made. The driver sets its streams when it starts: for colour, start it again with
`color:=true`. The projector can be switched while the driver runs:
`rosrun dynamic_reconfigure dynparam set /camera/stereo_module emitter_enabled 0` (or `rosrun rqt_reconfigure
rqt_reconfigure`).

The camera must hang off the robot's TF tree (`rosrun tf tf_echo base_link camera_link` answers), so that
`camera_link` (and `base_link`, for the published poses) can be looked up, and the VIO's `vio_odom` joins the
Jackal's tree through `base_link`. If it doesn't answer, give the measured
mount with `mount:=` (the comment at the top of `realsense.launch` has the upright and upside-down cases).

## 2. Running the VIO live

With the camera running (section 1), the Jackal laptop joins the Jackal's roscore. Before the first run, sync the laptop's clock to the Jackal's with
chrony: the poses carry the Jackal's camera time stamps (the laptop's clock was 6.2 s off once). Start with the robot
standing still.

```bash
export ROS_MASTER_URI=http://<Jackal IP>:11311 ROS_IP=<Jackal laptop IP>
roslaunch stereo_vio openvins.launch            # OpenVINS
roslaunch stereo_vio openvins_loop.launch       # OpenVINS + loop closure
roslaunch stereo_vio letvins.launch             # LET-VINS
roslaunch stereo_vio letvins_loop.launch        # LET-VINS + loop closure
```

One at a time. By default a live run is rviz and the published topics only:
- no reference or ground truth;
- no recording, no video, no plot window;
- no files in `data/`.

rviz opens with the map, the poses and the images ([The live view](#the-live-view-rviz); `rviz:=false` for none,
e.g. over ssh without a display).

The estimator still needs its config as a file. It goes to `/tmp/stereo_vio/<launch name>`. LET-VINS and
`loop_fusion` also write a few result files of their own there: `vio.csv`, `vio_loop.csv`, and `loop_fusion`'s results
when it stops. They are overwritten at the next start and gone after a reboot.

Arguments: `camera`, `front_end`, `transport`, `rviz`, `save`, `record`, `odom_topic`, `run`
([configuration.md](configuration.md#launch-arguments)). To keep a run, `save:=true` writes `data/runs/<run>`: the
config, the trajectory and the timing ([What a run writes](#6-what-a-run-writes-datarunsrun)). `record:=true`
implies it. For example, to record a live run for comparing later:
`roslaunch stereo_vio letvins_loop.launch run:=hall_1 record:=true odom_topic:=/odometry/filtered`.

LET-VINS runs LET-NET2 on the GPU (`let_device: "cuda"` in `config/letvins.yaml`). If the GPU libraries are missing it
stops at start; see [configuration.md](configuration.md#cpu-or-gpu-for-let-net2).

### Published poses

`vio_pose.py` (`config/pose_output.yaml`) publishes the pose of **`camera_link`** (the RealSense, at its left infrared
lens: x forward, y left, z up, the same axes as `base_link`) in the frame **`vio_odom`**, which is pinned where
`camera_link` was at the start: the origin at its first pose, x along its forward direction then, z up along gravity.
Driving forward makes x grow; turning left makes the yaw positive.

| topic | type | what |
|---|---|---|
| `/stereo_vio/odometry` | `nav_msgs/Odometry` | the estimator's own estimate (raw VIO) |
| `/stereo_vio/path` | `nav_msgs/Path` | the same, a pose every 0.1 m |
| `/stereo_vio/odometry_loop` | `nav_msgs/Odometry` | with loop closure (`*_loop.launch`) |
| `/stereo_vio/path_loop` | `nav_msgs/Path` | the same, a pose every 0.1 m |
| `/stereo_vio/odometry_reference` | `nav_msgs/Odometry` | the robot's odometry (`odom_topic`, default `/odometry/filtered`) as `camera_link`, for comparing by eye |
| `/stereo_vio/path_reference` | `nav_msgs/Path` | the same, a pose every 0.1 m |

- Both VIO tracks start together at (0, 0, 0) and part only where a loop closes.
- The reference track is the Jackal's odometry (`base_link` in `odom`) moved to `camera_link` with `/tf_static`.
  It starts with its first message after the VIO's start, at the VIO's pose at that time stamp: same position and
  heading (as `eval_runs.py`'s `align.method: start`). With `/odometry/filtered` at 50 Hz that is within 20 ms of
  the VIO's start, at the origin of `vio_odom`. The two paths then part only as either drifts.
- If the camera's and the odometry's clocks differ, it never starts, and `vio_pose` warns.
- Only the pose is filled in (no twist, zero covariance).
- OpenVINS's track comes at the IMU rate (about 200 Hz), LET-VINS's once per processed camera frame.
- `body_frame: base_link` in `config/pose_output.yaml` publishes the robot's pose instead (`camera_link` sits about
  0.12 m ahead of it and swings around it in turns on the spot).
- TF: one tree with the Jackal's. `vio_odom` hangs below the Jackal's frames, which all keep their parents (an `odom`
  frame, where the Jackal publishes one, stays the root):

  ```
  [odom ->] base_link -> chassis_link -> ... -> camera_link -> camera_*_frame -> camera_*_optical_frame   (the Jackal's)
            base_link -> vio_odom -> vio_world                                                           (vio_pose.py)
  ```

  - `base_link -> vio_odom` on `/tf`, placed so that, seen from `vio_odom`, `camera_link` is on the raw estimate,
    and with it `base_link` and every frame on the robot. At most 20 times a second, at the estimate's stamps.
    `rosrun tf tf_echo vio_odom camera_link` gives the same pose as `/stereo_vio/odometry`.
  - `vio_odom -> vio_world` on `/tf_static`: the estimator's world frame placed in `vio_odom`, set at the first
    estimate.
  - The loop-corrected pose is on `/stereo_vio/odometry_loop` only: TF follows the raw estimate, which doesn't jump.
  - The estimators' own TF is off: OpenVINS's (`global -> imu -> cam0, cam1`) by its parameters, and LET-VINS's
    (`world -> body -> camera`) goes to `/let_vins_estimator/tf` instead of `/tf`.

  Names and rate are in `config/pose_output.yaml` (`tf_parent`, `estimator_frame`, `tf_period`).

The visual map (`vio_map.py`, the same config file), `sensor_msgs/PointCloud2` in `vio_odom`:

| topic | what |
|---|---|
| `/stereo_vio/map` | the estimator's 3D points (from its keyframes), each feature once, at its latest estimate; once a second |
| `/stereo_vio/map_points` | the latest keyframe's points: what the estimator tracks now |
| `/stereo_vio/map_loop` | with loop closure: the map with each point moved by its keyframe's pose-graph correction |
| `/stereo_vio/path_graph` | with loop closure (`nav_msgs/Path`): `camera_link` at the keyframes after the pose graph, redrawn at each optimisation |

- The points come from the keyframes, which both estimators already publish for `loop_fusion`:
  - LET-VINS: `/let_vins_estimator/keyframe_point`;
  - OpenVINS: `/ov_msckf/loop_feats`.
- Points farther than 20 m from their keyframe are left out (`map_max_range`). The published clouds keep one point
  per 5 cm cube (`map_voxel`).
- `/stereo_vio/path_loop` only grows: its past poses keep the correction they had when published. `path_graph` and
  `map_loop` are redrawn after each optimisation, so they show the whole loop-closed trajectory and map.

Check from any machine on the Jackal's roscore:

```bash
rostopic hz /stereo_vio/odometry
rostopic echo -n 1 /stereo_vio/odometry_loop
```

### The live view (rviz)

`rviz/view.rviz`, opened by the live launch files (`rviz:=true`, the default) and by `compare.launch rviz:=true`.
Fixed frame `vio_odom`; the view orbits around the camera (`camera_link`, where the estimate puts it) and follows it.

| display | what |
|---|---|
| map (grey), map (loop closure) (pink) | `/stereo_vio/map`, `/stereo_vio/map_loop` |
| tracked points (green) | `/stereo_vio/map_points` |
| path (odometry) (white, thick), camera (odometry) (white arrow) | `/stereo_vio/path_reference`, `/stereo_vio/odometry_reference`: the Jackal's `/odometry/filtered` (`odom_topic`; `none` hides it) |
| path (yellow) | `/stereo_vio/path`, the raw estimate |
| path (loop closure) (red), path (pose graph) (pink) | `/stereo_vio/path_loop`, `/stereo_vio/path_graph` |
| camera (axes), camera (loop closure) (red arrow) | `camera_link` (the raw estimate, by TF), `/stereo_vio/odometry_loop` |
| left camera, right camera (left column) | the images the estimator gets: `/camera/infra1/image_rect_raw`, `/camera/infra2/image_rect_raw` (under `/stereo_vio` with `transport:=compressed`) |
| tracks (bottom) | the tracking image with the keypoints, left and right side by side |

The tracking image:
- **LET-VINS** (`/let_vins_estimator/image_track`): draws the keypoints on LET-NET2's feature maps, which its KLT
  tracks on (`draw_on: "let"` in `config/letvins.yaml`; `"image"` draws them on the camera images). With
  `front_end:=klt` there are no maps, and it draws on the images.
- **OpenVINS** (`/ov_msckf/trackhist`): draws on the images it tracks on: the camera images, or with `front_end:=let`
  LET-NET2's maps.

The keypoints' colour shows how long each has been tracked (LET-VINS: blue new, red long; green arrows: the motion
since the last frame, green dots: the right image's matches).

The image displays subscribe to `/stereo_vio/view/left`, `/stereo_vio/view/right` and `/stereo_vio/view/tracks`. The
launch file remaps these to the run's topics, so the same view works for both estimators, every `camera` and every
`transport`. With `transport:=raw`, the camera images in rviz are a second copy of each image stream over the cable
(one per subscribing node). Untick them in the Displays panel to save that. Ctrl+S in rviz saves layout changes into
`rviz/view.rviz`.

Underneath, the estimators publish the IMU's pose (`camera_imu_optical_frame`: z forward, x right, y down) in a world
frame of their own: OpenVINS on `/ov_msckf/odomimu` (frame `global`), LET-VINS on `/let_vins_estimator/odometry`
(frame `world`), and `loop_fusion` on `/loop_fusion/odometry_rect`. `vio_pose.py` converts these with the camera's
`/tf_static`.

## 3. Loop closure

`*_loop.launch` (and `compare.launch loop:=true`) run VINS-Fusion's `loop_fusion` next to the estimator. It recognises
a place it has seen before (BRIEF + DBoW2 on infra1's images), checks the match geometrically (PnP on the estimator's
3D points), and optimises a pose graph over x, y, z and yaw (roll and pitch don't drift: the IMU sees gravity). Nothing
is fed back into the estimator. Settings: `config/loop_fusion.yaml`.

- A loop needs the robot back at a place **facing the same way**, after more than about 10 m of driving (the search
  skips the newest 50 keyframes, 0.2 m apart). Drive laps of the same route in the same direction.
- It corrects drift where loops close, not a scale error spread over the whole path.
- The loop-corrected track jumps when a loop closes. In the run folder, `trajectory_rect.txt` is the loop-corrected
  estimate next to the raw `trajectory.txt`. When the launch ends, `loop_fusion` also writes `loops.txt` (the
  accepted loops; empty: none), `trajectory_keyframes.txt` / `trajectory_loop.txt` (the keyframes before / after the
  last optimisation) and `map_vio.ply` / `map_loop.ply`.

## 4. Recording a bag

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

Record with no VIO running (the same goes for `record:=true`'s `run.bag`). Otherwise the bag's `/tf` holds that
run's `base_link -> vio_odom`, and a replay publishes it next to the new run's. The rviz view then jumps between the
two; the estimate and its files are not affected.

## 5. Comparison against the Jackal's odometry (bags)

`compare.launch` runs an estimator on a recorded bag, with the Jackal's `/odometry/filtered` next to its estimate.
It needs a roscore of its own: a replay publishes the bag's `/tf`, `/clock` and odometry, which must never reach the
Jackal's roscore, so `compare.launch` stops unless `ROS_MASTER_URI` is this machine.

By default it writes no files: the plot window (and rviz with `rviz:=true`) only, as a live run. To evaluate runs
with `eval_runs.py`, save them: `save:=true` and a new `run:=` name each time. Their files go to `data/runs/<run>`.

```bash
export ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1
roslaunch stereo_vio compare.launch vio:=openvins bag:=/home/ims/vio_test.bag                    # watch only, no files
roslaunch stereo_vio compare.launch vio:=openvins bag:=/home/ims/vio_test.bag save:=true run:=ov_1
roslaunch stereo_vio compare.launch vio:=openvins bag:=/home/ims/vio_test.bag save:=true run:=ov_loop_1 loop:=true
roslaunch stereo_vio compare.launch vio:=letvins  bag:=/home/ims/vio_test.bag save:=true run:=lv_1
roslaunch stereo_vio compare.launch vio:=letvins  bag:=/home/ims/vio_test.bag save:=true run:=lv_loop_1 loop:=true
rosrun stereo_vio eval_runs.py --config $(rospack find stereo_vio)/config/eval.yaml \
  ov_1 lv_1 ov_loop_1:trajectory_rect.txt lv_loop_1:trajectory_rect.txt
```

- `vio:=` (`openvins` or `letvins`) is required. `run:=` names the run (default: the estimator's name). Write them
  exactly so: `name:=value`, no spaces.
- Files only with `save:=true`, or with `record:=true` (`run.bag`) or `video:=true` (`view.mp4`), which save the run
  too. Without saving, the estimator's config goes to `/tmp/stereo_vio/<run>`, as live.
- The launch starts its own roscore, plays the bag (after 5 s) and ends when the bag ends.
- A window shows the tracking image next to a top view of the estimate against `/odometry/filtered` (`plot:=false` to
  skip it). With `loop:=true` the loop-corrected track is drawn dashed.
- Start the bag with the robot standing still for a few seconds: OpenVINS initialises then (static initialisation,
  with zero-velocity updates while the robot stands).
- An estimator that falls behind loses the rest of the bag when the launch ends. The evaluation's `cover` column
  shows it. Replay slower (`rate:=0.5`) or use the GPU for LET-NET2.
- The published poses (section 2) come out here too.

`eval_runs.py <run>` compares the run's `trajectory.txt`; `<run>:trajectory_rect.txt` its loop-corrected track. It
prints a table and shows a figure (top view, the odometry thick black; ATE bars). With `--save` (or `save: true` in
`config/eval.yaml`) it also writes `data/eval/eval_<date>.png` and `.txt`; by default it writes nothing.

How the tracks are compared (`align.method: start`): each estimate is moved to `base_link` (with the camera's
`/tf_static`, recorded in the run's `camera_frames.yaml`), so `base_link` is compared with `base_link`. The odometry's
first pose is the origin, x its forward direction. Each estimate is placed on the odometry's pose at its own first
time stamp and turned about z only. Nothing is fitted, so the error is the drift since the start. The line under the
table says when each estimate started (`1 at +4.3 s`); if the robot stood still until then, both start at (0, 0).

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

## 6. What a run writes (`data/runs/<run>/`)

Only saved runs write these: `save:=true`, or `record:=true` (live and bags) or `video:=true` (bags). Otherwise there
are no files in `data/`; the estimator's config is in `/tmp/stereo_vio/<run>`.

| file | |
|---|---|
| `trajectory.txt` | the estimate (TUM: time x y z qx qy qz qw; the IMU's pose in the estimator's world frame) |
| `trajectory_rect.txt` | with loop closure: the loop-corrected estimate |
| `odom.txt` | the reference (`odom_topic`), for the comparison |
| `camera_frames.yaml` | the IMU's pose on the robot (from `/tf_static`), for the comparison |
| `letvins.yaml` (+ `_cam0/1.yaml`), `openvins/` | the estimator's config as used (calibration from the camera + `config/`) |
| `letvins_timing.txt`, `openvins_timing.txt` | time per frame |
| `loop_fusion.yaml`, `loops.txt`, `map_*.ply`, `trajectory_keyframes.txt`, `trajectory_loop.txt` | with loop closure |
| `view.mp4` | with `plot:=true video:=true` (compare.launch) |
| `run.bag` | with `record:=true` |

Time per frame, e.g. for LET-VINS (must stay well under 33 ms at 30 Hz):

```bash
awk 'NR>1{s+=$4;n++;if($4>m)m=$4} END{printf "front end %.1f ms mean, %.1f max\n",s/n,m}' data/runs/lv_1/letvins_timing.txt
awk -F, 'NR>1{s+=$8;n++} END{printf "OpenVINS %.1f ms mean\n",s/n*1000}' data/runs/ov_1/openvins_timing.txt
```
