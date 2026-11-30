#!/usr/bin/env python
"""Live view of a stereo_vio run in one OpenCV window, recorded to a video:
  left   the estimator's tracking image (~image_topic: LET-VINS ~image_track, OpenVINS trackhist)
  right  top view of base_link: the reference (~reference_topic, e.g. the Jackal's /odometry/filtered; thick black)
         and the estimate (thin), with the current horizontal error, the heading difference, and both tracks' path
         length and distance from the start (a scale error shows as the ratio of the two)

The estimate is the IMU's pose. It is moved to base_link with the run's camera_frames.yaml, as eval_runs.py does
(vio_start.py writes it into ~run_dir at the start; the mount comes from ~eval_config when its root isn't base_link).
The view starts at the reference's first pose: it is the origin, with x its forward direction (yaw only, z up),
like eval_runs.py's align.method start. The first estimate pose is put on the reference's pose at the same stamp
(the first pose itself while the robot stands still), turned about z only (both are gravity-aligned), and both move
on from there. The distance between the tracks is therefore the drift since the start. With ~reference_topic none,
the estimate is shown alone, from its first pose (origin, x forward).
~loop_topic (none, or loop_fusion's /loop_fusion/odometry_rect: the estimate with the latest loop correction applied,
in the estimator's world frame) adds the loop-corrected track (dashed), moved and placed with the estimate's own
anchor, so both start together and part only when a loop closes; the text gives its error and the size of the
correction.

Video (~video: its path, or none): ~video_fps frames per second of the tracking image's stamps, so 1 s of video is
1 s of the run, live or on a bag. It runs from the first tracking image to shutdown, with a last frame written then.
The window needs a display (DISPLAY); without one, only the video is recorded. q or Esc closes the window, and the
video keeps recording.

Params (all required): ~run_dir, ~image_topic, ~pose_topic, ~reference_topic, ~loop_topic, ~eval_config, ~video,
~video_fps, ~period (seconds between redraws of the top view). Python 3 (ROS Noetic).
"""
from __future__ import division, print_function

import math
import os
import threading
import time

import cv2
import matplotlib
matplotlib.use("Agg")  # drawn off-screen, shown with OpenCV
import matplotlib.pyplot as plt
import numpy as np
import yaml

import eval_runs

NAME = "live_plot"
HEIGHT = 540            # window height [px]; the top view is HEIGHT x HEIGHT
MAX_IMAGE_WIDTH = 1080  # a wider tracking image (stereo: left | right) is shrunk to this width
POSE_TYPES = ("nav_msgs/Odometry", "geometry_msgs/PoseStamped", "geometry_msgs/PoseWithCovarianceStamped")
MAX_GAP = 0.5           # [s] the reference is interpolated only between stamps this close
MIN_STEP = 0.05         # [m] path length: steps shorter than this are summed until they reach it (VIO jitter at rest)
MAX_VIDEO_GAP = 2.0     # [s] a longer jump in the tracking image's stamps restarts the video clock (no frozen frames)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Track(object):
    """One pose topic as rows (t, x, y, z, yaw) of a body frame: the message's frame moved by T_msg_body"""

    def __init__(self, T_msg_body):
        self.R_off, self.t_off = T_msg_body[:3, :3], T_msg_body[:3, 3]
        self.lock = threading.Lock()
        self.rows, self.cache = [], np.zeros((0, 5))

    def add(self, stamp, p, q):
        R = eval_runs.quat_to_rot(*q)
        Rb = R.dot(self.R_off)
        pb = np.asarray(p, float) + R.dot(self.t_off)
        with self.lock:
            if self.rows and stamp <= self.rows[-1][0]:
                return
            self.rows.append((stamp, pb[0], pb[1], pb[2], math.atan2(Rb[1, 0], Rb[0, 0])))

    def array(self):  # called from the drawing thread only
        with self.lock:
            new = self.rows[len(self.cache):]
        if new:
            self.cache = np.vstack([self.cache, np.array(new)])
        return self.cache


def at(rows, t):
    """(x, y, z, yaw) of rows interpolated at t, or None outside them or in a gap"""
    if len(rows) == 0 or t < rows[0, 0] or t > rows[-1, 0]:
        return None
    i = int(np.searchsorted(rows[:, 0], t))
    if rows[i, 0] == t:
        return rows[i, 1:]
    a, b = rows[i - 1], rows[i]
    if b[0] - a[0] > MAX_GAP:
        return None
    f = (t - a[0]) / (b[0] - a[0])
    return np.r_[a[1:4] + f * (b[1:4] - a[1:4]), a[4] + f * wrap(b[4] - a[4])]


class PathLength(object):
    """Horizontal path length of a growing track, in steps of at least MIN_STEP (so jitter at rest doesn't add up)"""

    def __init__(self):
        self.length, self.last, self.n = 0.0, None, 0

    def update(self, xy):
        for x, y in xy[self.n:]:
            if self.last is None:
                self.last = (x, y)
                continue
            d = math.hypot(x - self.last[0], y - self.last[1])
            if d >= MIN_STEP:
                self.length += d
                self.last = (x, y)
        self.n = len(xy)
        return self.length


class View(object):
    """The top view (matplotlib, off-screen) and the window/video frame, independent of ROS"""

    def __init__(self, label, color, est, ref, ref_label, loop=None, loop_color=None):
        self.label, self.color, self.est, self.ref, self.ref_label = label, color, est, ref, ref_label
        self.loop, self.loop_color = loop, loop_color  # the loop-corrected track (a Track, base_link) or None
        self.anchor = None  # (index of the first estimate row used, stamp, 2x2 R, translation xyz, yaw offset)
        self.start = None   # (xy, 2x2 R): the reference's first pose, the origin of the view
        self.est_len, self.ref_len = PathLength(), PathLength()
        self.fig = plt.figure(figsize=(HEIGHT / 100.0, HEIGHT / 100.0), dpi=100)
        self.ax = self.fig.add_axes([0.13, 0.08, 0.83, 0.72])
        self.image_size = None  # (width, height) of the tracking-image panel, fixed by the first image
        self.texts = []

    def find_anchor(self, est, ref):
        if self.ref is None:  # the estimate alone: its first pose at the origin, heading along +x
            c, s = math.cos(-est[0, 4]), math.sin(-est[0, 4])
            R = np.array([[c, -s], [s, c]])
            return 0, est[0, 0], R, np.r_[-R.dot(est[0, 1:3]), -est[0, 3]], -est[0, 4]
        if len(ref) == 0:
            return None
        # the start frame: the reference's first pose is the origin, its heading +x (yaw only, z up)
        c, s = math.cos(-ref[0, 4]), math.sin(-ref[0, 4])
        self.start = (ref[0, 1:3].copy(), np.array([[c, -s], [s, c]]))
        for i in np.nonzero((est[:, 0] >= ref[0, 0]) & (est[:, 0] <= ref[-1, 0]))[0][:200]:
            r = at(ref, est[i, 0])
            if r is not None:
                dyaw = wrap(r[3] - est[i, 4])
                c, s = math.cos(dyaw), math.sin(dyaw)
                R = np.array([[c, -s], [s, c]])
                t = np.r_[r[:2] - R.dot(est[i, 1:3]), r[2] - est[i, 3]]
                return i, est[i, 0], R, t, dyaw
        return None

    def draw(self):
        """The top view as a BGR image, HEIGHT x HEIGHT"""
        ax = self.ax
        ax.cla()
        est = self.est.array()
        ref = self.ref.array() if self.ref is not None else None
        if self.anchor is None and len(est):
            self.anchor = self.find_anchor(est, ref)
        title = self.label + ("  vs  " + self.ref_label if self.ref is not None else "")
        for text in self.texts:
            text.remove()
        self.texts = [self.fig.text(0.5, 0.965, title, ha="center", va="top", fontsize=10, weight="bold")]
        if self.anchor is None:
            what = "the first pose" if len(est) == 0 else "%s at the first pose" % self.ref_label
            ax.text(0.5, 0.5, "waiting for " + what, transform=ax.transAxes, ha="center", va="center", fontsize=10)
            ax.set_xticks([])
            ax.set_yticks([])
        else:
            i0, t0, R, t, dyaw = self.anchor
            e = est[i0:]
            exy = e[:, 1:3].dot(R.T) + t[:2]
            lines = []
            show = lambda xy: xy  # noqa: E731  (without a reference, exy is already in its start frame)
            if ref is not None:
                p0, S = self.start
                show = lambda xy: (np.asarray(xy) - p0).dot(S.T)  # noqa: E731  (odom frame -> start frame)
                # k: the latest estimate pose the reference already covers
                k = int(np.nonzero(e[:, 0] <= ref[-1, 0])[0][-1]) if np.any(e[:, 0] <= ref[-1, 0]) else -1
                r = ref[ref[:, 0] >= t0]
                ref_xy = show(ref[:, 1:3])  # the whole reference, from its first pose
                ax.plot(ref_xy[:, 0], ref_xy[:, 1], "-", color="black", lw=2.2, label=self.ref_label, zorder=1)
                rk = at(ref, e[k, 0]) if k >= 0 else None
                if rk is not None:
                    rr = r[r[:, 0] <= e[k, 0]]
                    rk_xy = show(rk[:2])
                    ax.plot(rk_xy[0], rk_xy[1], "o", color="black", ms=6, zorder=3)
                    err = math.hypot(exy[k, 0] - rk[0], exy[k, 1] - rk[1])
                    head = math.degrees(wrap(e[k, 4] + dyaw - rk[3]))
                    lines.append("t %.1f s   error %.2f m   heading %+.1f deg" % (e[k, 0] - ref[0, 0], err, head))
                    lv, lr = self.est_len.update(exy[:k + 1]), self.ref_len.update(rr[:, 1:3])
                    dv = math.hypot(*(exy[k] - exy[0]))
                    dr = math.hypot(rk[0] - rr[0, 1], rk[1] - rr[0, 2]) if len(rr) else 0.0
                    lines.append("path        VIO %6.2f m   ref %6.2f m%s" % (lv, lr, "   (%.3f)" % (lv / lr) if lr > 0.5 else ""))
                    lines.append("from start  VIO %6.2f m   ref %6.2f m%s" % (dv, dr, "   (%.3f)" % (dv / dr) if dr > 0.5 else ""))
            else:
                lv = self.est_len.update(exy)
                lines.append("t %.1f s   path %.2f m   from start %.2f m" % (e[-1, 0] - t0, lv, math.hypot(*exy[-1])))
            loop_xy = None
            lp = self.loop.array() if self.loop is not None else np.zeros((0, 5))
            lp = lp[lp[:, 0] >= t0]
            if len(lp):
                lxy = lp[:, 1:3].dot(R.T) + t[:2]  # the estimate's anchor: both are in the estimator's world frame
                text = []
                if ref is not None and np.any(lp[:, 0] <= ref[-1, 0]):
                    j = int(np.nonzero(lp[:, 0] <= ref[-1, 0])[0][-1])
                    rj = at(ref, lp[j, 0])
                    if rj is not None:
                        text.append("error %.2f m" % math.hypot(lxy[j, 0] - rj[0], lxy[j, 1] - rj[1]))
                # the correction applied: the loop track against the estimate at the same stamp (the newest the
                # estimate covers; odometry_rect comes at the IMU's rate, ahead of the camera-rate pose)
                inside = np.nonzero(lp[:, 0] <= e[-1, 0])[0]
                v = at(e, lp[inside[-1], 0]) if len(inside) else None
                if v is not None:
                    j = inside[-1]
                    vxy = R.dot(v[:2]) + t[:2]
                    text.append("correction %.2f m %+.1f deg" % (math.hypot(*(lxy[j] - vxy)),
                                                                 math.degrees(wrap(lp[j, 4] - v[3]))))
                lines.append("loop        " + "   ".join(text))
                loop_xy = show(lxy)
            exy = show(exy)
            ax.plot(exy[:, 0], exy[:, 1], "-", color=self.color, lw=1.3, label=self.label, zorder=2)
            ax.plot(exy[-1, 0], exy[-1, 1], "o", color=self.color, ms=6, mec="black", mew=0.5, zorder=4)
            if loop_xy is not None:
                ax.plot(loop_xy[:, 0], loop_xy[:, 1], "--", color=self.loop_color, lw=1.3,
                        label=self.label + " + loop closure", zorder=3)
                ax.plot(loop_xy[-1, 0], loop_xy[-1, 1], "o", color=self.loop_color, ms=5, mec="black", mew=0.5,
                        zorder=5)
            ax.plot(0, 0, "s", color="black", ms=5, zorder=4)
            pts = np.vstack([exy] + ([] if ref is None else [ref_xy]) + ([] if loop_xy is None else [loop_xy]))
            lo, hi = pts.min(0), pts.max(0)
            c, span = (lo + hi) / 2, max(2.0, (hi - lo).max() * 1.1)
            ax.set_xlim(c[0] - span / 2, c[0] + span / 2)
            ax.set_ylim(c[1] - span / 2, c[1] + span / 2)
            ax.set_aspect("equal")
            ax.grid(True, color="0.88", lw=0.6)
            ax.tick_params(labelsize=8)
            ax.set_xlabel("x [m]: forward at %s" % ("the reference's first pose" if ref is not None else "the start"),
                          fontsize=8)
            ax.set_ylabel("y [m]", fontsize=8)
            ax.legend(loc="lower right", fontsize=8, framealpha=0.85)
            for j, line in enumerate(lines):
                self.texts.append(self.fig.text(0.04, 0.925 - j * 0.032, line, ha="left", va="top", fontsize=8.5,
                                                family="monospace"))
        self.fig.canvas.draw()
        w, h = self.fig.canvas.get_width_height()
        rgb = np.frombuffer(self.fig.canvas.tostring_rgb(), np.uint8).reshape(h, w, 3)
        return cv2.resize(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), (HEIGHT, HEIGHT))

    def panel(self, image, note):
        """The tracking image letterboxed into the panel (its size is fixed by the first image)"""
        if self.image_size is None:
            if image is None:
                return None
            h, w = image.shape[:2]
            width = int(min(MAX_IMAGE_WIDTH, round(w * HEIGHT / float(h)))) // 2 * 2  # even, for the video encoder
            self.image_size = (width, HEIGHT)
        W, H = self.image_size
        out = np.full((H, W, 3), 40, np.uint8)
        if image is not None:
            h, w = image.shape[:2]
            s = min(W / float(w), H / float(h))
            img = cv2.resize(image, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA)
            y, x = (H - img.shape[0]) // 2, (W - img.shape[1]) // 2
            out[y:y + img.shape[0], x:x + img.shape[1]] = img
        if note:
            for color, thick in (((0, 0, 0), 4), ((255, 255, 255), 1)):
                cv2.putText(out, note, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, thick, cv2.LINE_AA)
        return out


def decode(msg):
    """sensor_msgs/Image (bgr8, rgb8, mono8) as a BGR array"""
    ch = {"bgr8": 3, "rgb8": 3, "mono8": 1}.get(msg.encoding)
    if ch is None:
        return None
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if ch == 1:
        return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    return a


class VideoClock(object):
    """Writes frames at fps of the shown data's stamps"""

    def __init__(self, path, fps):
        self.path, self.fps, self.writer, self.next_t, self.frames = path, fps, None, None, 0

    def feed(self, frame, stamp):
        if self.writer is None:
            h, w = frame.shape[:2]
            self.writer = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
            if not self.writer.isOpened():
                raise IOError("could not open %s for writing" % self.path)
        if self.next_t is None or stamp < self.next_t - 1.0 / self.fps or stamp - self.next_t > MAX_VIDEO_GAP:
            self.next_t = stamp
        while self.next_t <= stamp:
            self.writer.write(frame)
            self.frames += 1
            self.next_t += 1.0 / self.fps

    def close(self, frame):
        if self.writer is None:
            return
        if frame is not None:
            self.writer.write(frame)
            self.frames += 1
        self.writer.release()


def main():
    import rospy
    import rostopic
    from sensor_msgs.msg import Image

    rospy.init_node(NAME)
    p = {k: rospy.get_param("~" + k) for k in ("run_dir", "image_topic", "pose_topic", "reference_topic",
                                                "loop_topic", "eval_config", "video", "video_fps", "period")}
    cfg = yaml.safe_load(open(p["eval_config"]))
    run = os.path.basename(p["run_dir"].rstrip("/"))
    label = eval_runs.label_of(run)
    colors = eval_runs.need(cfg, "colors")
    color = colors[1] if "_openvins_" in run else colors[0]  # as eval_runs.py's figures: LET-VINS first, OpenVINS second

    def subscribe(topic, track):
        """waits for the topic's type (Odometry, PoseStamped or PoseWithCovarianceStamped), then feeds track"""
        def callback(msg):
            pose = msg.pose.pose if hasattr(msg.pose, "pose") else msg.pose
            o = pose.orientation
            track.add(msg.header.stamp.to_sec(), (pose.position.x, pose.position.y, pose.position.z),
                      (o.x, o.y, o.z, o.w))

        def wait():
            cls = None
            while cls is None and not rospy.is_shutdown():
                cls, _, _ = rostopic.get_topic_class(topic)
                if cls is None:
                    time.sleep(0.5)
            if cls is None:
                return
            if cls._type not in POSE_TYPES:
                rospy.logerr("%s: %s is %s, not a pose type", NAME, topic, cls._type)
                return
            rospy.Subscriber(topic, cls, callback, queue_size=1000)
            rospy.loginfo("%s: %s (%s)", NAME, topic, cls._type)
        th = threading.Thread(target=wait)
        th.daemon = True
        th.start()

    ref = None
    if p["reference_topic"] != "none":
        ref = Track(np.eye(4))
        subscribe(p["reference_topic"], ref)

    latest = {"msg": None, "new": False}
    lock = threading.Lock()

    def on_image(msg):
        with lock:
            latest["msg"], latest["new"] = msg, True
    rospy.Subscriber(p["image_topic"], Image, on_image, queue_size=2, buff_size=2 ** 24)

    window = bool(os.environ.get("DISPLAY"))
    if window:
        try:
            cv2.namedWindow(label, cv2.WINDOW_AUTOSIZE)
        except cv2.error:
            window = False
    if not window:
        rospy.logwarn("%s: no display, so no window%s", NAME, "" if p["video"] == "none" else "; recording the video only")
    clock = VideoClock(p["video"], float(p["video_fps"])) if p["video"] != "none" else None

    frames_path = os.path.join(p["run_dir"], "camera_frames.yaml")
    est, view, plot_img, image, stamp, last_draw, frame = None, None, None, None, None, 0.0, None
    rospy.loginfo("%s: %s, tracking image %s, pose %s, reference %s, loop %s, video %s", NAME, label,
                  p["image_topic"], p["pose_topic"], p["reference_topic"], p["loop_topic"], p["video"])
    while not rospy.is_shutdown():
        if est is None and os.path.isfile(frames_path) and time.time() - os.path.getmtime(frames_path) > 0.5:
            try:
                T_base_imu, how = eval_runs.T_base_imu(p["run_dir"], cfg)
            except SystemExit:  # eval_runs.fail: the mount is missing; it has said why
                rospy.logfatal("%s: no base_link pose for the IMU (see above)", NAME)
                return
            est = Track(np.linalg.inv(T_base_imu))
            subscribe(p["pose_topic"], est)
            loop = None
            if p["loop_topic"] != "none":  # the loop-corrected odometry: the same IMU pose, so the same move to base_link
                loop = Track(np.linalg.inv(T_base_imu))
                subscribe(p["loop_topic"], loop)
            view = View(label, color, est, ref, p["reference_topic"], loop, colors[2])
            rospy.loginfo("%s: the estimate moved to base_link with %s", NAME, how)
        with lock:
            msg, new = latest["msg"], latest["new"]
            latest["new"] = False
        if new:
            image, stamp = decode(msg), msg.header.stamp.to_sec()
        if view is not None and time.time() - last_draw >= float(p["period"]):
            plot_img, last_draw = view.draw(), time.time()
        if view is not None and plot_img is not None:
            note = None if image is not None else "waiting for " + p["image_topic"]
            pan = view.panel(image, note)
            if pan is not None:
                frame = np.hstack([pan, plot_img])
                if clock is not None and new:
                    try:
                        clock.feed(frame, stamp)
                    except IOError as e:
                        rospy.logerr("%s: %s; no video", NAME, e)
                        clock = None
                if window:
                    cv2.imshow(label, frame)
        if window:
            key = cv2.waitKey(15) & 0xFF
            if key in (ord("q"), 27):
                cv2.destroyWindow(label)
                window = False
        else:
            time.sleep(0.015)
    if clock is not None:
        if view is not None and frame is not None:
            frame = np.hstack([view.panel(image, None), view.draw()])
        clock.close(frame)
        print("%s: %s, %d frames (%.1f s)" % (NAME, p["video"], clock.frames, clock.frames / clock.fps))


if __name__ == "__main__":
    main()
