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
Only the pose is filled in (no twist, zero covariance).

tf, in a tree of its own (body_frame keeps its parent in the Jackal's tree, odom -> base_link -> ... -> camera_link):
  /tf_static  world_frame -> estimator_frame: the anchor (the estimator's world frame placed in world_frame); it makes
              world_frame known to rviz, and vio_map.py reads it
  /tf         world_frame -> estimate_frame: body_frame's raw estimate, at most once per tf_period (rviz follows it)

Params (all required): ~config (config/pose_output.yaml), ~raw_input, ~loop_input (none: no loop track), ~imu_topic.
Python 3 (ROS Noetic).
"""
from __future__ import division, print_function

import math

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu

KEYS = ("body_frame", "world_frame", "estimator_frame", "estimate_frame", "tf_period", "raw_odometry", "raw_path",
        "loop_odometry", "loop_path", "path_spacing")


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


def imu_to_body(buf, imu_topic, body):
    """(the IMU's frame, T_imu_body): the frame from the first imu_topic message, the transform from /tf_static (buf
    must be listening); None on shutdown"""
    imu_frame = rospy.wait_for_message(imu_topic, Imu).header.frame_id
    while not rospy.is_shutdown():
        try:
            tf = buf.lookup_transform(imu_frame, body, rospy.Time(0), rospy.Duration(2.0)).transform
            return imu_frame, homogeneous(quat_to_R(tf.rotation), [tf.translation.x, tf.translation.y, tf.translation.z])
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            rospy.logwarn("%s: waiting for /tf_static %s -> %s", rospy.get_name(), imu_frame, body)
    return None


def transform_msg(parent, child, T, stamp):
    """geometry_msgs/TransformStamped of T (child's pose in parent)"""
    out = TransformStamped()
    out.header.stamp = stamp
    out.header.frame_id = parent
    out.child_frame_id = child
    out.transform.translation.x, out.transform.translation.y, out.transform.translation.z = T[:3, 3]
    r = out.transform.rotation
    r.x, r.y, r.z, r.w = R_to_quat(T[:3, :3])
    return out


class VioPose(object):
    def __init__(self):
        path = rospy.get_param("~config")
        cfg = yaml.safe_load(open(path))
        missing = [k for k in KEYS if k not in cfg]
        if missing:
            raise RuntimeError("%s has no %s" % (path, ", ".join(missing)))
        self.body = cfg["body_frame"]
        self.world = cfg["world_frame"]
        self.estimator_frame = cfg["estimator_frame"]
        self.estimate_frame = cfg["estimate_frame"]
        self.tf_period = float(cfg["tf_period"])
        self.spacing = float(cfg["path_spacing"])
        raw_input = rospy.get_param("~raw_input")
        loop_input = rospy.get_param("~loop_input")
        imu_topic = rospy.get_param("~imu_topic")

        # T_imu_body: the IMU's frame (the estimate's) from the IMU messages, the transform from /tf_static
        buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(buf)
        found = imu_to_body(buf, imu_topic, self.body)
        if found is None:
            return
        imu_frame, self.T_imu_body = found
        rospy.loginfo("vio_pose: %s's pose (from %s's) in %s, on %s%s; tf %s -> %s (anchor) and %s", self.body,
                      imu_frame, self.world, cfg["raw_odometry"],
                      " and " + cfg["loop_odometry"] if loop_input != "none" else "", self.world, self.estimator_frame,
                      self.estimate_frame)
        self.static_tf = tf2_ros.StaticTransformBroadcaster()
        self.tf = tf2_ros.TransformBroadcaster()
        self.last_tf = None  # stamp of the last estimate_frame transform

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
            self.static_tf.sendTransform(transform_msg(self.world, self.estimator_frame, self.anchor,
                                                       msg.header.stamp))
        T = self.anchor.dot(T)
        track = self.tracks[name]
        if name == "raw" and (self.last_tf is None or (msg.header.stamp - self.last_tf).to_sec() >= self.tf_period):
            self.last_tf = msg.header.stamp
            self.tf.sendTransform(transform_msg(self.world, self.estimate_frame, T, msg.header.stamp))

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
