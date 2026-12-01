#!/usr/bin/env python
"""The estimator's poses for other nodes, live and on bags, as nav_msgs/Odometry and nav_msgs/Path of one frame on the
robot (~config's body_frame, e.g. camera_link or base_link):
  raw    the estimator's own estimate (OpenVINS /ov_msckf/odomimu, LET-VINS /let_vins_estimator/odometry)
  loop   with loop:=true, the same with loop_fusion's latest loop correction (/loop_fusion/odometry_rect)
  reference  with ~reference_input (e.g. the Jackal's /odometry/filtered, base_link in odom): the same frame from the
         robot's odometry, for comparing by eye (rviz). body_frame from the odometry's child frame by /tf_static. It starts
         with its first message after the raw estimate's start, put on the estimate's pose at that stamp (position
         and heading, as eval_runs.py's align.method start); they part as either drifts.

The estimators publish the IMU's pose (the RealSense's camera_imu_optical_frame: z forward, x right, y down) in a world
frame of their own (z up along gravity; origin and heading wherever they initialised). This node moves it to body_frame
(T_imu_body from /tf_static, the IMU's frame_id from the first ~imu_topic message) and expresses it in world_frame:
z up along gravity, the origin at body_frame's first estimated pose and x along its heading then (yaw only, no roll or
pitch). Both tracks share that anchor, so they start together at zero and part only where a loop closes. body_frame's
x axis must point forward (camera_link, base_link: yes; an optical frame: no).
Only the pose is filled in (no twist, zero covariance).

tf, one tree with the robot's: world_frame hangs below the robot's frames, which all keep their parents (an odom frame
stays the root):
  /tf         tf_parent -> world_frame (tf_parent: base_link, above body_frame in the robot's tree), placed so that
              body_frame, seen from world_frame, is on its raw estimate. At most once per tf_period, at the estimate's
              stamp, with tf_parent -> body_frame looked up at that stamp (static for base_link -> camera_link).
  /tf_static  world_frame -> estimator_frame: the anchor (the estimator's world frame placed in world_frame); vio_map.py
              reads it

Params (all required): ~config (config/pose_output.yaml), ~raw_input, ~loop_input (none: no loop track),
~reference_input (none: no reference track), ~imu_topic.
Python 3 (ROS Noetic).
"""
from __future__ import division, print_function

import bisect
import math
import threading
from collections import deque

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu

KEYS = ("body_frame", "world_frame", "tf_parent", "estimator_frame", "tf_period", "raw_odometry", "raw_path",
        "loop_odometry", "loop_path", "reference_odometry", "reference_path", "path_spacing")
PENDING = 500  # reference messages kept while the estimate hasn't reached their stamps (10 s of a 50 Hz odometry)
RAW_KEEP = 6000  # raw poses kept until the reference is placed (30 s of OpenVINS's 200 Hz)
TF_WAIT = 1.0  # [s] of estimates a transform waits for tf_parent -> body_frame at its stamp before a newer one replaces it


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


def yaw_only(T):
    """T's position with only its heading (body x axis projected on the horizontal plane): no roll or pitch"""
    h = math.atan2(T[1, 0], T[0, 0])
    c, s = math.cos(h), math.sin(h)
    return homogeneous(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), T[:3, 3])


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
        self.tf_parent = cfg["tf_parent"]
        self.estimator_frame = cfg["estimator_frame"]
        self.tf_period = float(cfg["tf_period"])
        self.spacing = float(cfg["path_spacing"])
        raw_input = rospy.get_param("~raw_input")
        loop_input = rospy.get_param("~loop_input")
        reference_input = rospy.get_param("~reference_input")
        imu_topic = rospy.get_param("~imu_topic")

        # T_imu_body: the IMU's frame (the estimate's) from the IMU messages, the transform from /tf_static
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf)
        found = imu_to_body(self.buf, imu_topic, self.body)
        if found is None:
            return
        imu_frame, self.T_imu_body = found
        rospy.loginfo("vio_pose: %s's pose (from %s's) in %s, on %s%s%s; tf %s -> %s, %s -> %s (anchor)", self.body,
                      imu_frame, self.world, cfg["raw_odometry"],
                      " and " + cfg["loop_odometry"] if loop_input != "none" else "",
                      "; %s's on %s" % (reference_input, cfg["reference_odometry"]) if reference_input != "none" else "",
                      self.tf_parent, self.world, self.world, self.estimator_frame)
        self.static_tf = tf2_ros.StaticTransformBroadcaster()
        self.tf = tf2_ros.TransformBroadcaster()
        self.last_tf = None  # stamp of the last tf_parent -> world_frame transform
        self.tf_due = None  # (stamp, body_frame in world_frame): the raw estimate the next transform is made from
        self.tf_warned = False

        self.lock = threading.Lock()
        self.anchor = None  # world_frame <- the estimator's world frame, set by the first raw estimate
        self.tracks = {}
        self.add_track("raw", cfg["raw_odometry"], cfg["raw_path"])
        rospy.Subscriber(raw_input, Odometry, self.estimate, callback_args="raw", queue_size=200)
        if loop_input != "none":
            self.add_track("loop", cfg["loop_odometry"], cfg["loop_path"])
            rospy.Subscriber(loop_input, Odometry, self.estimate, callback_args="loop", queue_size=200)
        self.ref_pending = None  # the reference's messages until it is placed
        if reference_input != "none":
            self.add_track("reference", cfg["reference_odometry"], cfg["reference_path"])
            self.raw_stamps, self.raw_poses = [], []  # the raw estimate (world_frame) until the reference is placed
            self.ref_pending = deque(maxlen=PENDING)
            self.ref_body = None  # T_child_body: body_frame in the odometry's child frame (base_link)
            self.ref_anchor = None  # world_frame <- the odometry's frame
            self.raw_start = None  # (t0, pose): the estimate's first pose (world_frame's origin)
            self.warned = self.warned_clock = False
            rospy.Subscriber(reference_input, Odometry, self.reference, queue_size=200)

    def add_track(self, name, odometry_topic, path_topic):
        path = Path()
        path.header.frame_id = self.world
        self.tracks[name] = {"odom": rospy.Publisher(odometry_topic, Odometry, queue_size=100),
                             "path_pub": rospy.Publisher(path_topic, Path, queue_size=1, latch=True)
                             if self.spacing > 0 else None,
                             "path": path, "last": None}

    def estimate(self, msg, name):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T = homogeneous(quat_to_R(q), [p.x, p.y, p.z]).dot(self.T_imu_body)  # body_frame in the estimator's world
        if self.anchor is None:
            if name != "raw":
                return  # the loop track starts with the raw one, on its anchor
            self.anchor = np.linalg.inv(yaw_only(T))
            self.static_tf.sendTransform(transform_msg(self.world, self.estimator_frame, self.anchor,
                                                       msg.header.stamp))
        T = self.anchor.dot(T)
        if name == "raw":
            self.send_tf(msg.header.stamp, T)
        self.publish(name, T, msg.header.stamp)
        if name == "raw" and self.ref_pending is not None:
            with self.lock:
                if self.ref_anchor is None:
                    if self.raw_start is None:
                        self.raw_start = (msg.header.stamp.to_sec(), T)
                    self.raw_stamps.append(msg.header.stamp.to_sec())
                    self.raw_poses.append(T)
                    if len(self.raw_stamps) > RAW_KEEP:  # not placed for long (clocks apart?): keep the newest
                        del self.raw_stamps[:RAW_KEEP // 2], self.raw_poses[:RAW_KEEP // 2]
                self.flush_reference()

    def send_tf(self, stamp, T):
        """tf_parent -> world_frame from the raw estimate T (body_frame in world_frame) at stamp, at most once per
        tf_period. A transform waits (up to TF_WAIT of later estimates) until tf_parent -> body_frame is known at its
        stamp, then T_parent_world = T_parent_body * T^-1."""
        if self.tf_due is None and (self.last_tf is None or (stamp - self.last_tf).to_sec() >= self.tf_period):
            self.tf_due = (stamp, T)
        if self.tf_due is None:
            return
        due_stamp, due_T = self.tf_due
        try:
            tf = self.buf.lookup_transform(self.tf_parent, self.body, due_stamp).transform
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            if (stamp - due_stamp).to_sec() > TF_WAIT:
                if not self.tf_warned:
                    rospy.logwarn("vio_pose: no tf %s -> %s at the estimate's stamps (%s): %s is not linked to the "
                                  "robot's tree yet", self.tf_parent, self.body, str(e).strip(), self.world)
                    self.tf_warned = True
                self.tf_due = None  # a newer estimate next
            return
        T_parent_body = homogeneous(quat_to_R(tf.rotation), [tf.translation.x, tf.translation.y, tf.translation.z])
        self.tf.sendTransform(transform_msg(self.tf_parent, self.world, T_parent_body.dot(np.linalg.inv(due_T)),
                                            due_stamp))
        self.last_tf, self.tf_due = due_stamp, None

    def reference(self, msg):
        with self.lock:
            self.ref_pending.append(msg)
            self.flush_reference()

    def flush_reference(self):
        """publish the pending reference messages that can be placed (called with self.lock held)"""
        while self.ref_pending:
            msg = self.ref_pending[0]
            if self.ref_body is None:
                try:
                    tf = self.buf.lookup_transform(msg.child_frame_id, self.body, rospy.Time(0)).transform
                except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                    if not self.warned:
                        rospy.logwarn("vio_pose: waiting for /tf_static %s -> %s (the reference's body)",
                                      msg.child_frame_id, self.body)
                        self.warned = True
                    return
                self.ref_body = homogeneous(quat_to_R(tf.rotation),
                                            [tf.translation.x, tf.translation.y, tf.translation.z])
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            P = homogeneous(quat_to_R(q), [p.x, p.y, p.z]).dot(self.ref_body)  # body_frame in the odometry's frame
            if self.ref_anchor is None:
                t = msg.header.stamp.to_sec()
                if self.raw_start is None:
                    return  # no estimate yet
                t0 = self.raw_start[0]  # the estimate's first pose: world_frame's origin
                if t < t0:
                    self.ref_pending.popleft()  # before the estimate's start: not shown
                    continue
                if t > self.raw_stamps[-1]:
                    if t > self.raw_stamps[-1] + 2.0 and not self.warned_clock:
                        rospy.logwarn("vio_pose: the reference's stamps are %.1f s ahead of the estimate's: are the "
                                      "camera's and the odometry's clocks the same?", t - self.raw_stamps[-1])
                        self.warned_clock = True
                    return  # the estimate hasn't reached this stamp yet
                i = bisect.bisect_left(self.raw_stamps, t)
                if i > 0 and t - self.raw_stamps[i - 1] < self.raw_stamps[i] - t:
                    i -= 1
                # the reference's first pose onto the estimate's at that stamp: same position and heading
                self.ref_anchor = yaw_only(self.raw_poses[i]).dot(np.linalg.inv(yaw_only(P)))
                rospy.loginfo("vio_pose: reference starts %.3f s after the estimate, on its pose then", t - t0)
                self.raw_stamps, self.raw_poses = [], []
            self.ref_pending.popleft()
            self.publish("reference", self.ref_anchor.dot(P), msg.header.stamp)

    def publish(self, name, T, stamp):
        track = self.tracks[name]
        out = Odometry()
        out.header.stamp = stamp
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
            track["path"].header.stamp = stamp
            track["path_pub"].publish(track["path"])


def main():
    rospy.init_node("vio_pose")
    VioPose()
    rospy.spin()


if __name__ == "__main__":
    main()
