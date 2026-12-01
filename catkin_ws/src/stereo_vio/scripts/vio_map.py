#!/usr/bin/env python
"""The visual map and the pose graph, live and on bags, in world_frame (config/pose_output.yaml), next to vio_pose.py's
poses (rviz/view.rviz shows them):
  map         sensor_msgs/PointCloud2 (x y z): the estimator's keyframe points, each feature once at its latest
              estimate; points farther than map_max_range from their keyframe's IMU are left out, and the cloud is
              thinned to one point per map_voxel cube. Latched, every map_period.
  map_points  the latest keyframe's points (what the estimator tracks now), at each keyframe
  map_loop    with ~loop_input: the map with each point moved by its keyframe's pose-graph correction, so it closes
              where the loops close (and moves again at each optimisation)
  graph_path  with ~loop_input: nav_msgs/Path of body_frame at loop_fusion's keyframes after the pose graph, the whole
              loop-closed trajectory redrawn at each optimisation (vio_pose.py's loop_path only grows)

Input: the estimator's keyframes, the IMU pose (~keyframe_pose, nav_msgs/Odometry) and its points (~keyframe_points,
sensor_msgs/PointCloud: x y z in the estimator's world frame; one channel per point, values [x y u v feature_id]) with
the same stamp. LET-VINS: /let_vins_estimator/keyframe_pose + keyframe_point; OpenVINS: /ov_msckf/loop_pose +
loop_feats (each frame's active features). These are what loop_fusion reads too. ~loop_input: loop_fusion's
/loop_fusion/pose_graph_path (its keyframes' IMU poses after the 4-DoF pose graph, in the estimator's world frame, the
same stamps as the estimator's keyframes) or none. A point's correction is that of the latest loop_fusion keyframe at
or before its keyframe: T_loop * T_vio^-1, with T_vio the estimator's pose at that keyframe.
The estimator's world frame is placed in world_frame by vio_pose.py's anchor, read from /tf_static
(world_frame -> estimator_frame); body_frame's offset from the IMU comes from /tf_static as in vio_pose.py.

Params (all required): ~config (config/pose_output.yaml), ~keyframe_pose, ~keyframe_points, ~loop_input (none: no
loop map, no graph path), ~imu_topic. Python 3 (ROS Noetic).
"""
from __future__ import division, print_function

import threading
from collections import OrderedDict

import message_filters
import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud, PointCloud2, PointField

import vio_pose

KEYS = ("body_frame", "world_frame", "estimator_frame", "map", "map_points", "map_loop", "graph_path", "map_period",
        "map_max_range", "map_voxel")
POSE_KEEP = 120.0  # [s] the estimator's keyframe poses kept to match loop_fusion's keyframes (it runs behind)
FIELDS = [PointField("x", 0, PointField.FLOAT32, 1), PointField("y", 4, PointField.FLOAT32, 1),
          PointField("z", 8, PointField.FLOAT32, 1)]


def stamp_key(t):
    return int(round(t * 1e6))  # [us]: the same keyframe's stamp in both nodes' messages


def rotations(q):
    """(n, 3, 3) rotation matrices of (n, 4) quaternions x y z w"""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)


def qmul(a, b):
    """Hamilton products of quaternions x y z w (broadcast over the leading axes)"""
    ax, ay, az, aw = np.moveaxis(np.asarray(a, float), -1, 0)
    bx, by, bz, bw = np.moveaxis(np.asarray(b, float), -1, 0)
    return np.stack([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz], -1)


def moved(T, xyz):
    return xyz.dot(T[:3, :3].T) + T[:3, 3]


def thinned(xyz, voxel):
    """one point per voxel cube (the first one stored), in the stored order"""
    if voxel <= 0 or len(xyz) == 0:
        return xyz
    q = np.clip(np.floor(xyz / voxel).astype(np.int64) + (1 << 20), 0, (1 << 21) - 1)
    _, first = np.unique((q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2], return_index=True)
    return xyz[np.sort(first)]


def cloud(frame, stamp, xyz):
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.height, msg.width = 1, len(xyz)
    msg.fields = FIELDS
    msg.is_bigendian = False
    msg.point_step, msg.row_step = 12, 12 * len(xyz)
    msg.is_dense = True
    msg.data = np.ascontiguousarray(xyz, np.float32).tobytes()
    return msg


class Points(object):
    """each feature once: its latest position (the estimator's world frame) and the stamp of the keyframe it came with"""

    def __init__(self):
        self.rows = {}  # feature id -> row
        self.xyz = np.zeros((4096, 3))
        self.t = np.zeros(4096)

    def add(self, t, ids, xyz):
        rows = np.empty(len(ids), int)
        for k, i in enumerate(ids):
            r = self.rows.get(i)
            if r is None:
                r = self.rows[i] = len(self.rows)
            rows[k] = r
        if len(self.rows) > len(self.t):
            n = max(len(self.rows), 2 * len(self.t))
            self.xyz = np.vstack([self.xyz, np.zeros((n - len(self.t), 3))])
            self.t = np.concatenate([self.t, np.zeros(n - len(self.t))])
        self.xyz[rows] = xyz
        self.t[rows] = t

    def copy(self):
        n = len(self.rows)
        return self.xyz[:n].copy(), self.t[:n].copy()


class VioMap(object):
    def __init__(self):
        path = rospy.get_param("~config")
        cfg = yaml.safe_load(open(path))
        missing = [k for k in KEYS if k not in cfg]
        if missing:
            raise RuntimeError("%s has no %s" % (path, ", ".join(missing)))
        self.body = cfg["body_frame"]
        self.world = cfg["world_frame"]
        self.estimator_frame = cfg["estimator_frame"]
        self.max_range = float(cfg["map_max_range"])
        self.voxel = float(cfg["map_voxel"])
        keyframe_pose = rospy.get_param("~keyframe_pose")
        keyframe_points = rospy.get_param("~keyframe_points")
        loop_input = rospy.get_param("~loop_input")
        imu_topic = rospy.get_param("~imu_topic")
        self.loop = loop_input != "none"

        self.lock = threading.Lock()
        self.points = Points()
        self.latest = None  # (stamp, xyz) of the latest keyframe's points
        self.poses = OrderedDict()  # stamp key -> (t, x y z, qx qy qz qw): the estimator's recent keyframe poses
        self.matched = {}  # stamp key -> the same, for loop_fusion's keyframes (kept)
        self.graph = None  # loop_fusion's latest pose_graph_path
        self.anchor = None  # world_frame <- the estimator's world frame, from /tf_static
        self.T_imu_body = None
        self.warned = False
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf)

        self.pub_map = rospy.Publisher(cfg["map"], PointCloud2, queue_size=1, latch=True)
        self.pub_points = rospy.Publisher(cfg["map_points"], PointCloud2, queue_size=1)
        if self.loop:
            self.pub_loop = rospy.Publisher(cfg["map_loop"], PointCloud2, queue_size=1, latch=True)
            self.pub_graph = rospy.Publisher(cfg["graph_path"], Path, queue_size=1, latch=True)
            rospy.Subscriber(loop_input, Path, self.graph_callback, queue_size=1)
        subs = [message_filters.Subscriber(keyframe_pose, Odometry, queue_size=50),
                message_filters.Subscriber(keyframe_points, PointCloud, queue_size=50)]
        self.sync = message_filters.TimeSynchronizer(subs, 50)
        self.sync.registerCallback(self.keyframe)
        rospy.Timer(rospy.Duration(float(cfg["map_period"])), self.publish)
        rospy.loginfo("vio_map: keyframes %s + %s -> %s, %s%s, in %s", keyframe_pose, keyframe_points, cfg["map"],
                      cfg["map_points"], "; %s -> %s, %s" % (loop_input, cfg["map_loop"], cfg["graph_path"])
                      if self.loop else "", self.world)
        if self.loop:  # the graph path is body_frame's (the keyframes' poses are the IMU's)
            found = vio_pose.imu_to_body(self.buf, imu_topic, self.body)
            if found is not None:
                self.T_imu_body = found[1]

    def keyframe(self, pose, points):
        if len(points.channels) != len(points.points) or any(len(c.values) < 5 for c in points.channels):
            if not self.warned:
                rospy.logwarn("vio_map: keyframe points without one [x y u v id] channel per point: skipped")
                self.warned = True
            return
        t = pose.header.stamp.to_sec()
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        xyz = np.array([(c.x, c.y, c.z) for c in points.points], float).reshape(-1, 3)
        ids = np.array([int(round(c.values[4])) for c in points.channels], np.int64)
        keep = np.all(np.isfinite(xyz), axis=1)
        if self.max_range > 0:
            keep &= np.linalg.norm(xyz - [p.x, p.y, p.z], axis=1) <= self.max_range
        xyz, ids = xyz[keep], ids[keep]
        with self.lock:
            self.poses[stamp_key(t)] = (t, p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            while self.poses and next(iter(self.poses.values()))[0] < t - POSE_KEEP:
                self.poses.popitem(last=False)
            self.points.add(t, ids.tolist(), xyz)
            self.latest = (pose.header.stamp, xyz)
        anchor = self.anchor
        if anchor is not None and self.pub_points.get_num_connections() > 0:
            self.pub_points.publish(cloud(self.world, pose.header.stamp, moved(anchor, xyz)))

    def graph_callback(self, msg):
        self.graph = msg  # used at the next map_period

    def find_anchor(self):
        try:
            tf = self.buf.lookup_transform(self.world, self.estimator_frame, rospy.Time(0)).transform
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        return vio_pose.homogeneous(vio_pose.quat_to_R(tf.rotation),
                                    [tf.translation.x, tf.translation.y, tf.translation.z])

    def publish(self, _event):
        if self.anchor is None:
            self.anchor = self.find_anchor()
            if self.anchor is None:
                return
        A = self.anchor
        with self.lock:
            if self.latest is None:
                return
            stamp = self.latest[0]
            xyz, ts = self.points.copy()
        self.pub_map.publish(cloud(self.world, stamp, thinned(moved(A, xyz), self.voxel)))
        graph = self.graph
        if not self.loop or graph is None or not graph.poses:
            return

        # loop_fusion's keyframes: their poses after the pose graph and, matched by stamp, as the estimator had them
        tg = np.array([ps.header.stamp.to_sec() for ps in graph.poses])
        pg = np.array([(ps.pose.position.x, ps.pose.position.y, ps.pose.position.z) for ps in graph.poses])
        qg = np.array([(ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w)
                       for ps in graph.poses])
        keys = [stamp_key(t) for t in tg]
        with self.lock:
            for k in keys:
                if k not in self.matched and k in self.poses:
                    self.matched[k] = self.poses[k]
        have = np.array([k in self.matched for k in keys])
        if have.any():
            vio = np.array([self.matched[k] for k in keys if k in self.matched])
            Rl, Rv = rotations(qg[have]), rotations(vio[:, 4:8])
            Rc = np.einsum("nij,nkj->nik", Rl, Rv)  # T_loop * T_vio^-1
            tc = pg[have] - np.einsum("nij,nj->ni", Rc, vio[:, 1:4])
            j = np.clip(np.searchsorted(tg[have], ts, side="right") - 1, 0, len(Rc) - 1)
            xyz_loop = np.einsum("nij,nj->ni", Rc[j], xyz) + tc[j]
            self.pub_loop.publish(cloud(self.world, stamp, thinned(moved(A, xyz_loop), self.voxel)))

        if self.T_imu_body is not None:  # body_frame's poses: A * T_loop * T_imu_body
            B = self.T_imu_body
            pos = moved(A, pg + np.einsum("nij,j->ni", rotations(qg), B[:3, 3]))
            quat = qmul(qmul(vio_pose.R_to_quat(A[:3, :3]), qg), vio_pose.R_to_quat(B[:3, :3]))
            out = Path()
            out.header.frame_id = self.world
            out.header.stamp = graph.header.stamp
            for ps, pp, qq in zip(graph.poses, pos, quat):
                o = PoseStamped()
                o.header.frame_id = self.world
                o.header.stamp = ps.header.stamp
                o.pose.position.x, o.pose.position.y, o.pose.position.z = pp
                o.pose.orientation.x, o.pose.orientation.y, o.pose.orientation.z, o.pose.orientation.w = qq
                out.poses.append(o)
            self.pub_graph.publish(out)


def main():
    rospy.init_node("vio_map")
    VioMap()
    rospy.spin()


if __name__ == "__main__":
    main()
