#!/usr/bin/env python
"""Write a run's estimator config from the Jackal's D435i, then become the estimator (os.execv), so one launch node
does both and the estimator starts only once its config exists. ROS Noetic, Python 3.

  vio_start.py letvins|openvins|loop_fusion --camera color|infra1|stereo --front-end klt|let --template T
               --run-dir D --save true|false [--bag BAG] [--input-prefix P] [--behind letvins|openvins] [--dry-run]
               [ROS remapping args, from roslaunch]

loop_fusion is VINS-Fusion's loop closure behind OpenVINS or LET-VINS (loop:=true in launch/include/openvins.launch / letvins.launch;
--behind names the estimator), started next to it by its own vio_start.py node: it reads cam0 only (infra1, or color
with --camera color), on the real images (also with front end let: BRIEF needs the images, not LET-NET2's maps).

--camera     color   /camera/color/image_raw                                  + /camera/imu (mono)
             infra1  /camera/infra1/image_rect_raw                            + /camera/imu (mono)
             stereo  /camera/infra1/image_rect_raw + /camera/infra2/image_rect_raw + /camera/imu
--front-end  letvins: klt = flow_type 0 (plain VINS-Fusion), let = flow_type 2 (LET-NET2 maps, LET-VINS)
             openvins: klt = stock OpenVINS on the images, let = stock OpenVINS on let_image_node's output
             (/let_net/<image topic>, which the launch starts; histogram_method NONE)
--template   letvins: config/letvins.yaml; openvins: the folder config/openvins (estimator_config.yaml + IMU file);
             loop_fusion: config/loop_fusion.yaml
--run-dir    the run's folder: data/runs/<run> (save:=true; the config, the trajectory and the timing go there) or,
             without saving, /tmp/stereo_vio/<run> (only what the nodes need: the config, camera_frames.yaml; the C++
             nodes' own result files land there too: let_vins vio.csv, loop_fusion vio_loop.csv and, when it stops,
             its results)
--save       true: also the timing files; false: none
--bag        read the calibration from this ROS 1 bag instead of the live topics
--input-prefix  the images come from PREFIX + the camera topic (/stereo_vio when the launch republishes the
             Jackal's JPEGs as raw images); the calibration topics (camera_info, /tf_static, IMU) are the camera's
--dry-run    write the config and print the estimator's command, don't start it

From the camera (the first message of each topic; /tf_static is latched; live, it waits for them):
  /camera/<stream>/camera_info   image size, pinhole intrinsics + plumb_bob (radtan) distortion (factory values)
  the images                     the camera frame (the image header's)
  /camera/imu                    the IMU frame
  /tf_static                     T_imu_cam of each camera, up the static transforms to a common root
Writes (in --run-dir; the timing files only with --save true):
  letvins:  letvins.yaml (+ letvins_cam0.yaml, _cam1.yaml), vio.csv (TUM poses, by let_vins), letvins_timing.txt
  openvins: openvins/ (estimator_config.yaml, kalibr_imu_chain.yaml, kalibr_imucam_chain.yaml), openvins_timing.txt
  both:     camera_frames.yaml (the IMU frame in the camera's root frame, for eval_runs.py and live_plot.py)
  loop_fusion: loop_fusion.yaml + loop_fusion_cam0.yaml (not camera_frames.yaml: the estimator's node writes it);
             loop_fusion itself writes vio_loop.csv while it runs and, when it stops, trajectory_keyframes.txt,
             trajectory_loop.txt, loops.txt, map_vio.ply, map_loop.ply (+ ba_*.txt)
"""
from __future__ import division, print_function

import argparse
import os
import re
import shutil
import sys
import time

import numpy as np
import yaml

NAME = "vio_start"
CAMERAS = {"color": ["color"], "infra1": ["infra1"], "stereo": ["infra1", "infra2"]}
IMAGE_TOPICS = {"color": "/camera/color/image_raw", "infra1": "/camera/infra1/image_rect_raw",
                "infra2": "/camera/infra2/image_rect_raw"}
IMU_TOPIC = "/camera/imu"
LET_PREFIX = "/let_net"  # let_image_node's output_prefix (launch/include/openvins.launch)
# the keys vio_start.py writes into let_vins' config; config/letvins.yaml must not set them
LETVINS_KEYS = ("num_of_cam", "imu_topic", "image0_topic", "image1_topic", "image_width", "image_height", "cam0_calib",
                "cam1_calib", "body_T_cam0", "body_T_cam1", "output_path", "flow_type", "timing_path")
# the keys config/loop_fusion.yaml must set (it can't set the ones write_loop_fusion writes)
LOOP_SETTINGS = ("keyframe_distance", "save_image")


def log(msg, *args):
    sys.stderr.write(NAME + ": " + (msg % args if args else msg) + "\n")
    sys.stderr.flush()


def fail(msg, *args):
    log(msg, *args)
    sys.exit(1)


def tf_matrix(tf):
    """4x4 matrix of a geometry_msgs/Transform"""
    q, t = tf.rotation, tf.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def add_tf(tree, msg):
    """/tf_static message into tree {child: (parent, T_parent_child)}; logs a child that two publishers disagree on
    (e.g. the Jackal's URDF and the RealSense driver both publishing the camera frames)"""
    for t in msg.transforms:
        new = (t.header.frame_id, tf_matrix(t.transform))
        old = tree.get(t.child_frame_id)
        if old is not None and (old[0] != new[0] or not np.allclose(old[1], new[1], atol=1e-6)):
            log("WARNING: /tf_static has %s twice: under %s and under %s (different values); the last one is used",
                t.child_frame_id, old[0], new[0])
        tree[t.child_frame_id] = new


def frame_pose(frame, tree):
    """(root frame, T_root_frame) up the static transforms from `frame`"""
    T = np.eye(4)
    seen = set()
    while frame in tree and frame not in seen:
        seen.add(frame)
        frame, T_parent = tree[frame]
        T = np.dot(T_parent, T)
    return frame, T


def read_bag(path, info_topics, image_topics, prefix):
    """({info topic: CameraInfo}, {image topic: frame_id}, IMU frame_id, tf tree) from a ROS 1 bag. The bag holds the
    camera's own topics, not the ones republished under prefix: each image's frame_id comes from what the replay
    plays, the raw images (no prefix) or their JPEGs (prefix: transport compressed)."""
    import rosbag
    if not os.path.isfile(path):
        fail("bag %s not found", path)
    bag = rosbag.Bag(path)
    recorded = bag.get_type_and_topic_info().topics
    sources = {t: t[len(prefix):] + ("/compressed" if prefix else "") for t in image_topics}
    needed = list(info_topics) + [sources[t] for t in image_topics] + [IMU_TOPIC, "/tf_static"]
    missing = [t for t in needed if t not in recorded]
    if missing:
        fail("%s has no %s (record them with record:=true, or rosbag record on the Jackal; transport raw plays the "
             "raw images, transport compressed their JPEGs)", path, ", ".join(missing))
    first, tree = {}, {}
    for _, msg, _ in bag.read_messages(topics=["/tf_static"]):  # all of them: one per publisher, latched
        add_tf(tree, msg)
    others = needed[:-1]
    for topic, msg, _ in bag.read_messages(topics=others):
        first.setdefault(topic, msg)
        if len(first) == len(others):
            break
    bag.close()
    return ({t: first[t] for t in info_topics}, {t: first[sources[t]].header.frame_id for t in image_topics},
            first[IMU_TOPIC].header.frame_id, tree)


def read_live(info_topics, image_topics, ros_argv):
    """read_bag's results from the live topics: the first camera_info, image and IMU message, and /tf_static (latched).
    Waits until it has them and /tf_static links each camera to the IMU, logging every 5 s what it still waits for."""
    import rospy
    from sensor_msgs.msg import CameraInfo, Image, Imu
    from tf2_msgs.msg import TFMessage

    first, tree = {}, {}
    # its own anonymous name: the roslaunch name (__name:=) is the estimator's, which this process becomes
    rospy.init_node(NAME, anonymous=True, argv=[a for a in ros_argv if not a.startswith("__name:=")],
                    disable_signals=True)
    subs = [rospy.Subscriber(t, CameraInfo, lambda m, t=t: first.setdefault(t, m), queue_size=1) for t in info_topics]
    subs += [rospy.Subscriber(t, Image, lambda m, t=t: first.setdefault(t, m), queue_size=1) for t in image_topics]
    subs.append(rospy.Subscriber(IMU_TOPIC, Imu, lambda m: first.setdefault(IMU_TOPIC, m), queue_size=1))
    subs.append(rospy.Subscriber("/tf_static", TFMessage, lambda m: add_tf(tree, m), queue_size=100))
    wanted = list(info_topics) + list(image_topics) + [IMU_TOPIC]

    def missing():
        left = [t for t in wanted if t not in first] + ([] if tree else ["/tf_static"])
        if left:
            return left
        imu_root = frame_pose(first[IMU_TOPIC].header.frame_id, tree)[0]
        return ["/tf_static linking %s to %s" % (first[t].header.frame_id, first[IMU_TOPIC].header.frame_id)
                for t in image_topics if frame_pose(first[t].header.frame_id, tree)[0] != imu_root]

    log("live: waiting for %s and /tf_static (ROS_MASTER_URI %s)", ", ".join(wanted), os.environ.get("ROS_MASTER_URI"))
    t0 = t_log = time.time()
    try:
        while missing():
            if rospy.is_shutdown():
                fail("ROS shut down while waiting")
            time.sleep(0.1)
            if time.time() - t_log >= 5.0:
                t_log = time.time()
                log("live: %.0f s, still waiting for %s. Is the camera running on the Jackal (launch/realsense.launch)?",
                    t_log - t0, ", ".join(missing()))
    except KeyboardInterrupt:
        fail("stopped while waiting for %s", ", ".join(missing()))
    time.sleep(0.5)  # the other publishers' latched /tf_static (robot_state_publisher, ...), if they come later
    for s in subs:
        s.unregister()
    rospy.signal_shutdown("config written")
    log("live: all there after %.1f s; %d static transforms", time.time() - t0, len(tree))
    return ({t: first[t] for t in info_topics}, {t: first[t].header.frame_id for t in image_topics},
            first[IMU_TOPIC].header.frame_id, tree)


def pinhole(info):
    """camera_info as a Kalibr pinhole-radtan camera"""
    D = list(info.D) + [0.0] * 5
    if info.distortion_model != "plumb_bob" or D[4]:
        fail("distortion %s %s not supported (plumb_bob without k3: pinhole radtan)", info.distortion_model,
             list(info.D))
    K = info.K
    return {"intrinsics": [K[0], K[4], K[2], K[5]], "distortion_coeffs": D[:4],
            "resolution": [info.width, info.height]}


def camera_setup(camera, bag, prefix, ros_argv):
    """(streams, cameras, extrinsics): the setup's streams, each one's pinhole camera, and T_imu_cam
    (p_imu = T * p_cam) from /tf_static. Stops if the cameras differ in size or /tf_static and camera_info disagree on
    the stereo baseline."""
    streams = CAMERAS[camera]
    info_topics = ["/camera/%s/camera_info" % s for s in streams]
    image_topics = [prefix + IMAGE_TOPICS[s] for s in streams]
    infos, frames, imu_frame, tree = (read_bag(bag, info_topics, image_topics, prefix) if bag else
                                      read_live(info_topics, image_topics, ros_argv))
    imu_root, T_root_imu = frame_pose(imu_frame, tree)
    extrinsics = []
    for t in image_topics:
        root, T_root_cam = frame_pose(frames[t], tree)
        if root != imu_root:
            fail("/tf_static doesn't link %s (%s) to %s (%s)", frames[t], root, imu_frame, imu_root)
        extrinsics.append(np.dot(np.linalg.inv(T_root_imu), T_root_cam))
    if camera == "stereo" and frames[image_topics[1]] == frames[image_topics[0]]:
        # realsense2_camera (ROS 1) stamps infra2's images (and camera_info) with infra1's optical frame; infra2's
        # offset is only in its camera_info, by the ROS stereo convention P = [fx 0 cx Tx; 0 fy cy Ty; 0 0 1 0],
        # Tx = -fx * baseline: infra2's optical centre is at (-Tx/fx, -Ty/fy, 0) in that frame
        P = infos[info_topics[1]].P
        if not P[0] or not P[5]:
            fail("infra2's images carry infra1's frame %s, and its camera_info has no projection matrix for the "
                 "baseline", frames[image_topics[1]])
        T_0_1 = np.eye(4)
        T_0_1[0, 3], T_0_1[1, 3] = -P[3] / P[0], -P[7] / P[5]
        extrinsics[1] = np.dot(extrinsics[0], T_0_1)
        log("stereo: infra2's images carry infra1's frame (%s), so infra2 is placed by its camera_info: "
            "%.4f m along x", frames[image_topics[1]], T_0_1[0, 3])
    cameras = [pinhole(infos[t]) for t in info_topics]
    if cameras[-1]["resolution"] != cameras[0]["resolution"]:
        fail("the two cameras differ in size: %s", [c["resolution"] for c in cameras])
    for s, cam, T in zip(streams, cameras, extrinsics):
        log("%s %s: %dx%d, fx %.2f fy %.2f cx %.2f cy %.2f, distortion %s, camera at (%.4f, %.4f, %.4f) m in the "
            "IMU frame %s", "bag" if bag else "live", s, cam["resolution"][0], cam["resolution"][1],
            cam["intrinsics"][0], cam["intrinsics"][1], cam["intrinsics"][2], cam["intrinsics"][3],
            cam["distortion_coeffs"], T[0, 3], T[1, 3], T[2, 3], imu_frame)
    if camera == "stereo":
        T_0_1 = np.dot(np.linalg.inv(extrinsics[0]), extrinsics[1])
        P = infos[info_topics[1]].P
        log("stereo: infra2 at (%.4f, %.4f, %.4f) m from infra1; baseline %.4f m in camera_info", T_0_1[0, 3],
            T_0_1[1, 3], T_0_1[2, 3], -P[3] / P[0])
        if P[0] and abs(np.linalg.norm(T_0_1[:3, 3]) + P[3] / P[0]) > 1e-3:
            fail("/tf_static and camera_info disagree on the stereo baseline")
    frames_info = {"root_frame": imu_root, "imu_frame": imu_frame, "T_root_imu": T_root_imu.tolist(),
                   "cameras": {s: {"frame": frames[t], "T_imu_cam": T.tolist()}
                               for s, t, T in zip(streams, image_topics, extrinsics)}}
    return streams, cameras, extrinsics, frames_info


def write_frames(run_dir, frames_info, source):
    """camera_frames.yaml: where the estimate's body (the IMU frame) sits in the camera's root frame (camera_link), for
    eval_runs.py, which needs the IMU in the robot's base_link (mount in config/eval.yaml + this)"""
    path = os.path.join(run_dir, "camera_frames.yaml")
    with open(path, "w") as f:
        f.write("# Written by vio_start.py from %s. The estimators' pose is the IMU frame's (imu_frame).\n"
                "# T_root_imu: p_root = T * p_imu, up /tf_static from imu_frame to root_frame.\n" % source)
        yaml.safe_dump(frames_info, f, default_flow_style=None)
    log("wrote %s (%s in %s)", path, frames_info["imu_frame"], frames_info["root_frame"])


def matrix_rows(T, indent):
    rows = [", ".join("%.12f" % v for v in r) for r in T]
    return ("\n" + " " * indent).join(r + "," for r in rows[:-1]) + "\n" + " " * indent + rows[-1]


def camodocal_pinhole(cam, name):
    fx, fy, cx, cy = cam["intrinsics"]
    k1, k2, p1, p2 = cam["distortion_coeffs"]
    w, h = cam["resolution"]
    return ("%%YAML:1.0\n---\n# Written by vio_start.py, overwritten each run.\nmodel_type: PINHOLE\ncamera_name: %s\n"
            "image_width: %d\nimage_height: %d\ndistortion_parameters:\n   k1: %r\n   k2: %r\n   p1: %r\n   p2: %r\n"
            "projection_parameters:\n   fx: %r\n   fy: %r\n   cx: %r\n   cy: %r\n"
            % (name, w, h, k1, k2, p1, p2, fx, fy, cx, cy))


def check_opencv(path, keys):
    """Reads `keys` back from `path` with OpenCV, as the estimators do: stops if one is missing or is a map"""
    import cv2
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    for key in keys:
        node = fs.getNode(key)
        if node.empty() or node.isMap():
            fail("OpenCV can't read %s from %s (a colon in a comment after the value?)", key, path)
    fs.release()


def write_letvins(a, setup, source):
    streams, cameras, extrinsics = setup
    settings = re.sub(r"\A%YAML:1.0\n(---\n)?", "", open(a.template).read())
    for k in LETVINS_KEYS:
        if re.search(r"^%s\s*:" % re.escape(k), settings, re.M):
            fail("%s sets %s, which vio_start.py writes (from the camera, the launch or the run folder)", a.template, k)
    w, h = cameras[0]["resolution"]
    m = re.search(r"^min_dist\s*:\s*([0-9.]+)", settings, re.M)
    if not m:
        fail("%s has no min_dist", a.template)
    min_dist = max(1, int(round(float(m.group(1)) * w / 640.0)))
    settings = settings[:m.start()] + "min_dist: %d # scaled by vio_start.py to %d px wide images, from %s" % (
        min_dist, w, m.group(1)) + settings[m.end():]

    out = os.path.join(a.run_dir, "letvins.yaml")
    calib = [("num_of_cam", len(streams)), ("imu_topic", '"%s"' % IMU_TOPIC), ("image_width", w), ("image_height", h),
             ("output_path", '"%s"' % a.run_dir), ("flow_type", 2 if a.front_end == "let" else 0),
             ("timing_path", '"%s"' % (os.path.join(a.run_dir, "letvins_timing.txt") if a.save else ""))]
    for i, (s, cam) in enumerate(zip(streams, cameras)):
        cam_file = os.path.join(a.run_dir, "letvins_cam%d.yaml" % i)  # VINS reads camN_calib relative to the config
        with open(cam_file, "w") as f:
            f.write(camodocal_pinhole(cam, "realsense_" + s))
        calib += [("image%d_topic" % i, '"%s"' % (a.input_prefix + IMAGE_TOPICS[s])),
                  ("cam%d_calib" % i, '"%s"' % os.path.basename(cam_file))]
    with open(out, "w") as f:
        f.write("%%YAML:1.0\n\n# Written by vio_start.py, overwritten each run. From %s:\n" % source)
        f.write("".join("%s: %s\n" % kv for kv in calib))
        for i, T in enumerate(extrinsics):
            f.write("body_T_cam%d: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n   data: [%s]\n"
                    % (i, matrix_rows(T, 10)))
        f.write("\n# From %s:\n" % a.template)
        f.write(settings)
    check_opencv(out, [k for k, _ in calib] + ["max_cnt", "min_dist", "let_device", "multiple_thread", "td"])
    log("wrote %s (flow_type %d, %s)", out, 2 if a.front_end == "let" else 0, ", ".join(IMAGE_TOPICS[s] for s in streams))
    return out


def set_value(text, key, value):
    line = re.compile(r"^%s\s*:.*$" % re.escape(key), re.M)
    if len(line.findall(text)) != 1:
        fail("estimator_config.yaml has no single %s line", key)
    return line.sub("%s: %s # vio_start.py" % (key, value), text)


def write_openvins(a, setup, source):
    streams, cameras, extrinsics = setup
    template = os.path.abspath(a.template)
    config_in = os.path.join(template, "estimator_config.yaml")
    if not os.path.isfile(config_in):
        fail("%s has no estimator_config.yaml (template)", template)
    if os.path.exists(os.path.join(template, "kalibr_imucam_chain.yaml")):
        fail("%s has a kalibr_imucam_chain.yaml, but the cameras come from the RealSense", template)
    out = os.path.join(a.run_dir, "openvins")
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(out)
    for name in sorted(os.listdir(template)):
        if os.path.isfile(os.path.join(template, name)) and name != "estimator_config.yaml":
            shutil.copyfile(os.path.join(template, name), os.path.join(out, name))
    text = open(config_in).read()
    td = yaml.safe_load(re.sub(r"\A%YAML:1.0[^\n]*\n", "", text)).get("timeshift_cam_imu")
    if not isinstance(td, (int, float)) or isinstance(td, bool):
        fail("%s: timeshift_cam_imu (td [s], image clock + td = IMU clock) missing or not a number", config_in)
    stereo = len(streams) == 2
    values = [("max_cameras", 2 if stereo else 1), ("use_stereo", "true" if stereo else "false"),
              ("record_timing_information", "true" if a.save else "false"),
              ("record_timing_filepath", '"%s"' % os.path.join(a.run_dir, "openvins_timing.txt"))]
    if a.front_end == "let":
        values.append(("histogram_method", '"NONE"'))  # the maps as LET-NET2 makes them, not equalised
    for k, v in values:
        text = set_value(text, k, v)
    text = re.sub(r"\A(%YAML:1.0[^\n]*\n)", r"\1\n# Written by vio_start.py from %s, overwritten each run\n"
                  % config_in, text)
    config = os.path.join(out, "estimator_config.yaml")
    with open(config, "w") as f:
        f.write(text)

    topic_prefix = (LET_PREFIX if a.front_end == "let" else "") + a.input_prefix
    lines = ["%YAML:1.0 # OpenCV, which reads this, needs this first line", "",
             "# Written by vio_start.py from %s, overwritten each run" % source,
             "# T_imu_cam: p_imu = T_imu_cam * p_cam. timeshift_cam_imu: image stamp + it = IMU clock (from %s)"
             % config_in]
    for i, (s, cam, T) in enumerate(zip(streams, cameras, extrinsics)):
        lines += ["cam%d:" % i, "  T_imu_cam:"]
        lines += ["    - [%s]" % ", ".join("%.10f" % x for x in row) for row in T]
        if stereo:
            lines.append("  cam_overlaps: [%d]" % (1 - i))
        lines += ["  camera_model: pinhole",
                  "  distortion_coeffs: [%s]" % ", ".join(repr(float(x)) for x in cam["distortion_coeffs"]),
                  "  distortion_model: radtan",
                  "  intrinsics: [%s]" % ", ".join(repr(float(x)) for x in cam["intrinsics"]),
                  "  resolution: [%d, %d]" % tuple(cam["resolution"]),
                  "  rostopic: %s" % (topic_prefix + IMAGE_TOPICS[s]),
                  "  timeshift_cam_imu: %r" % float(td)]
    with open(os.path.join(out, "kalibr_imucam_chain.yaml"), "w") as f:
        f.write("\n".join(lines) + "\n")

    check_opencv(config, [k for k, _ in values] + ["relative_config_imu", "relative_config_imucam", "timeshift_cam_imu"])
    parsed = yaml.safe_load(re.sub(r"\A%YAML:1.0[^\n]*\n", "", text))
    for key in ("relative_config_imu", "relative_config_imucam"):
        if not os.path.isfile(os.path.join(out, str(parsed.get(key, "")))):
            fail("estimator_config.yaml: %s names %s, not in %s", key, parsed.get(key), out)
    imu = yaml.safe_load(re.sub(r"\A%YAML:1.0[^\n]*\n", "", open(os.path.join(out, parsed["relative_config_imu"])).read()))
    if imu["imu0"]["rostopic"] != IMU_TOPIC:
        fail("%s: imu0 rostopic %s, the camera's IMU is %s", parsed["relative_config_imu"], imu["imu0"]["rostopic"],
             IMU_TOPIC)
    log("wrote %s (%s, images %s, td %g s)", out, "stereo" if stereo else "mono",
        ", ".join(topic_prefix + IMAGE_TOPICS[s] for s in streams), td)
    return config


def write_loop_fusion(a, setup, source):
    """loop_fusion's config (run_dir/loop_fusion.yaml + loop_fusion_cam0.yaml): cam0 from the camera, the keys fixed by
    what feeds it (a.behind: OpenVINS or LET-VINS), then config/loop_fusion.yaml"""
    streams, cameras, _ = setup
    settings = re.sub(r"\A%YAML:1.0\n(---\n)?", "", open(a.template).read())
    for k in LOOP_SETTINGS:
        if not re.search(r"^%s\s*:" % re.escape(k), settings, re.M):
            fail("%s has no %s", a.template, k)
    w, h = cameras[0]["resolution"]
    cam_file = os.path.join(a.run_dir, "loop_fusion_cam0.yaml")  # read relative to the config's folder
    with open(cam_file, "w") as f:
        f.write(camodocal_pinhole(cameras[0], "realsense_" + streams[0]))
    image_topic = a.input_prefix + IMAGE_TOPICS[streams[0]]  # the images themselves, also with front end let
    calib = [("image0_topic", '"%s"' % image_topic), ("cam0_calib", '"%s"' % os.path.basename(cam_file)),
             ("image_width", w), ("image_height", h),
             ("imu", 1),                 # the input is VIO: a 4-DoF pose graph (roll and pitch are observable)
             # OpenVINS's loop_feats leave the normalised coordinates at 0 (loop_fusion recomputes them from uv with
             # cam0's model); LET-VINS's keyframe_point carries them, as VINS-Fusion's does
             ("renormalize_points", 1 if a.behind == "openvins" else 0),
             ("output_path", '"%s"' % a.run_dir),  # vio_loop.csv
             ("result_dir", '"%s"' % a.run_dir),   # the patch's files, written when the node stops
             ("pose_graph_save_path", '"%s/"' % os.path.join(a.run_dir, "pose_graph")),
             ("load_previous_pose_graph", 0)]  # every run starts its own pose graph (no saved map)
    for k, _ in calib:
        if re.search(r"^%s\s*:" % re.escape(k), settings, re.M):
            fail("%s sets %s, which vio_start.py writes (from the camera or the run folder)", a.template, k)
    out = os.path.join(a.run_dir, "loop_fusion.yaml")
    with open(out, "w") as f:
        f.write("%%YAML:1.0\n\n# Written by vio_start.py, overwritten each run. From %s:\n" % source)
        f.write("".join("%s: %s\n" % kv for kv in calib))
        f.write("\n# From %s:\n" % a.template)
        f.write(settings)
    check_opencv(out, [k for k, _ in calib] + list(LOOP_SETTINGS))
    log("wrote %s (cam0 %s %dx%d, images %s)", out, streams[0], w, h, image_topic)
    return out


def find_executable(package, name):
    """the catkin executable `name` of `package` (devel space, as rosrun finds it)"""
    from catkin.find_in_workspaces import find_in_workspaces
    found = find_in_workspaces(search_dirs=["libexec"], project=package, path=name, first_match_only=True)
    if not found:
        fail("%s %s not found: build the workspace (catkin build %s)", package, name, package)
    return found[0]


def main():
    argv = sys.argv[1:]
    ros_argv = [x for x in argv if ":=" in x]  # roslaunch's __name:=, __log:= and remappings: passed on to the estimator
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("estimator", choices=["letvins", "openvins", "loop_fusion"])
    ap.add_argument("--camera", required=True, choices=sorted(CAMERAS))
    ap.add_argument("--front-end", required=True, choices=["klt", "let"])
    ap.add_argument("--template", required=True)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--save", required=True, choices=["true", "false"], help="true: also the timing files")
    ap.add_argument("--bag", default="")
    ap.add_argument("--input-prefix", default="")
    ap.add_argument("--behind", choices=["letvins", "openvins"], help="loop_fusion: the estimator that feeds it")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args([x for x in argv if ":=" not in x])
    a.save = a.save == "true"
    if a.input_prefix and not re.match(r"^(/[A-Za-z_][A-Za-z0-9_]*)+$", a.input_prefix):
        fail("--input-prefix %s: a topic namespace like /stereo_vio", a.input_prefix)
    if not os.path.exists(a.template):
        fail("template %s not found", a.template)
    a.run_dir = os.path.abspath(a.run_dir)
    if not os.path.isdir(a.run_dir):
        os.makedirs(a.run_dir)

    source = a.bag or time.strftime("the live topics, %Y-%m-%d %H:%M:%S")
    if (a.estimator == "loop_fusion") != bool(a.behind):
        fail("--behind (letvins or openvins) goes with loop_fusion, and only with it")
    if a.estimator == "loop_fusion":  # cam0 only; camera_frames.yaml is the estimator's node's
        camera = "color" if a.camera == "color" else "infra1"
        streams, cameras, extrinsics, _ = camera_setup(camera, a.bag, a.input_prefix, ros_argv)
        config = write_loop_fusion(a, (streams, cameras, extrinsics), source)
        cmd = [find_executable("loop_fusion", "loop_fusion_node"), config] + ros_argv
        if a.dry_run:
            log("dry run, not starting: %s", " ".join(cmd))
            return
        log("starting %s", " ".join(cmd))
        sys.stdout.flush()
        os.execv(cmd[0], cmd)

    streams, cameras, extrinsics, frames_info = camera_setup(a.camera, a.bag, a.input_prefix, ros_argv)
    setup = streams, cameras, extrinsics
    write_frames(a.run_dir, frames_info, source)  # live_plot.py reads it, saved or not
    if a.estimator == "letvins":
        config = write_letvins(a, setup, source)
        cmd = [find_executable("let_vins", "let_vins_node"), config] + ros_argv
    else:
        config = write_openvins(a, setup, source)
        cmd = [find_executable("ov_msckf", "run_subscribe_msckf"), "_config_path:=" + config] + ros_argv
    if a.dry_run:
        log("dry run, not starting: %s", " ".join(cmd))
        return
    log("starting %s", " ".join(cmd))
    sys.stdout.flush()
    os.execv(cmd[0], cmd)


if __name__ == "__main__":
    main()
