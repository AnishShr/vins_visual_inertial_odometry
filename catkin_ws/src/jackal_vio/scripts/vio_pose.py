#!/usr/bin/env python
"""The estimator's poses for other nodes, live and on bags, as nav_msgs/Odometry and nav_msgs/Path of one frame on the
robot (~config's body_frame, e.g. camera_link or base_link):
  raw    the estimator's own estimate (OpenVINS /ov_msckf/odomimu, LET-VINS /let_vins_estimator/odometry)
  loop   with loop:=true, the same with loop_fusion's latest loop correction (/loop_fusion/odometry_rect)

The estimators publish the IMU's pose (the RealSense's camera_imu_optical_frame: z forward, x right, y down) in a world
frame of their own (z up along gravity; origin and heading wherever they initialised). This node moves it to body_frame
(T_imu_body from /tf_static, the IMU's frame_id from the first ~imu_topic message) and expresses it in world_frame:
z up along gravity, the origin at body_frame's first estimated pose and x along its heading then (yaw only, no roll or
pitch). Both tracks share that anchor, so they start together at zero and part only where a loop closes. body_frame's
x axis must point forward (camera_link, base_link: yes; an optical frame: no).
Only the pose is filled in (no twist, zero covariance). No TF is broadcast (body_frame already has a parent: the
Jackal's odom -> base_link); in rviz, set the fixed frame to world_frame.

Params (all required): ~config (config/pose_output.yaml), ~raw_input, ~loop_input (none: no loop track), ~imu_topic.
Python 3 (ROS Noetic).
"""
from __future__ import division, print_function

import math

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu

KEYS = ("body_frame", "world_frame", "raw_odometry", "raw_path", "loop_odometry", "loop_path", "path_spacing")


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    """(x, y, z, w) of a rotation matrix"""
    t = np.trace(R)
    if t > 0:
        s = 2.0 * math.sqrt(t + 1.0)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def homogeneous(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


class VioPose(object):
    def __init__(self):
        path = rospy.get_param("~config")
        cfg = yaml.safe_load(open(path))
        missing = [k for k in KEYS if k not in cfg]
        if missing:
            raise RuntimeError("%s has no %s" % (path, ", ".join(missing)))
        self.body = cfg["body_frame"]
        self.world = cfg["world_frame"]
        self.spacing = float(cfg["path_spacing"])
        raw_input = rospy.get_param("~raw_input")
        loop_input = rospy.get_param("~loop_input")
        imu_topic = rospy.get_param("~imu_topic")

        # T_imu_body: the IMU's frame (the estimate's) from the IMU messages, the transform from /tf_static
        buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(buf)
        imu_frame = rospy.wait_for_message(imu_topic, Imu).header.frame_id
        tf = None
        while tf is None and not rospy.is_shutdown():
            try:
                tf = buf.lookup_transform(imu_frame, self.body, rospy.Time(0), rospy.Duration(2.0)).transform
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                rospy.logwarn("vio_pose: waiting for /tf_static %s -> %s", imu_frame, self.body)
        if tf is None:
            return
        self.T_imu_body = homogeneous(quat_to_R(tf.rotation), [tf.translation.x, tf.translation.y, tf.translation.z])
        rospy.loginfo("vio_pose: %s's pose (from %s's) in %s, on %s%s", self.body, imu_frame, self.world,
                      cfg["raw_odometry"], " and " + cfg["loop_odometry"] if loop_input != "none" else "")

        self.anchor = None  # world_frame <- the estimator's world frame, set by the first raw estimate
        self.tracks = {}
        self.add_track("raw", raw_input, cfg["raw_odometry"], cfg["raw_path"])
        if loop_input != "none":
            self.add_track("loop", loop_input, cfg["loop_odometry"], cfg["loop_path"])

    def add_track(self, name, topic, odometry_topic, path_topic):
        path = Path()
        path.header.frame_id = self.world
        self.tracks[name] = {"odom": rospy.Publisher(odometry_topic, Odometry, queue_size=100),
                             "path_pub": rospy.Publisher(path_topic, Path, queue_size=1, latch=True)
                             if self.spacing > 0 else None,
                             "path": path, "last": None}
        rospy.Subscriber(topic, Odometry, self.callback, callback_args=name, queue_size=200)

    def callback(self, msg, name):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T = homogeneous(quat_to_R(q), [p.x, p.y, p.z]).dot(self.T_imu_body)  # body_frame in the estimator's world
        if self.anchor is None:
            if name != "raw":
                return  # the loop track starts with the raw one, on its anchor
            heading = math.atan2(T[1, 0], T[0, 0])  # body_frame's x axis, projected on the horizontal plane
            c, s = math.cos(heading), math.sin(heading)
            self.anchor = np.linalg.inv(homogeneous(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), T[:3, 3]))
        T = self.anchor.dot(T)
        track = self.tracks[name]

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.world
        out.child_frame_id = self.body
        pose = out.pose.pose
        pose.position.x, pose.position.y, pose.position.z = T[:3, 3]
        x, y, z, w = R_to_quat(T[:3, :3])
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = x, y, z, w
        track["odom"].publish(out)

        if track["path_pub"] is not None and (track["last"] is None or
                                              np.linalg.norm(T[:3, 3] - track["last"]) >= self.spacing):
            track["last"] = T[:3, 3].copy()
            stamped = PoseStamped()
            stamped.header = out.header
            stamped.pose = pose
            track["path"].poses.append(stamped)
            track["path"].header.stamp = msg.header.stamp
            track["path_pub"].publish(track["path"])


def main():
    rospy.init_node("vio_pose")
    VioPose()
    rospy.spin()


if __name__ == "__main__":
    main()
