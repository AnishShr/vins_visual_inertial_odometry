#!/usr/bin/env python
"""Compare estimator runs (data/runs/<run>) with a reference recorded in the same run: the Jackal's odometry
(odom.txt), GNSS (gnss.txt) or mocap (groundtruth.txt). Settings: config/eval.yaml (every key required).

  eval_runs.py --config eval.yaml [--reference odom|gnss|mocap] [--max-gap S] [--dry-run] RUN[:FILE] [RUN[:FILE] ...]

RUN: a folder in <root>/data/runs (its name) or a path. :FILE evaluates another trajectory of the run (TUM, the IMU's
pose, in the run folder) in place of trajectory.txt: trajectory_rect.txt (loop:=true: the odometry with loop
closures, as published live), trajectory_loop.txt (its keyframes after the last pose graph optimisation; keyframes
are 0.2 m apart, so give --max-gap, e.g. 2). The same run can appear more than once. For each run:
  1. the estimate (trajectory.txt, TUM, the IMU frame's pose) is moved to the reference's point on the robot:
     base_link (odom, mocap) or the GNSS antenna, with T_base_imu = mount (eval.yaml) * T_root_imu
     (camera_frames.yaml, from the RealSense's /tf_static)
  2. its positions are interpolated at the reference's stamps (+ time_offset; only inside gaps <= max_gap)
  3. it is aligned to the reference: start (both from the reference's first pose, see below), or fitted (posyaw |
     se3 | sim3, on the whole run or its first first_s seconds)
  4. errors (horizontal or 3d): ATE RMSE, mean, max, final error and final error / reference path length; the Sim3
     scale is printed too (a scale error shows there, e.g. mono VIO). closure: the distance between the trajectory's
     first and last evaluated position; when the drive ends where it started (a mark on the floor), that is the
     trajectory's own error, whatever the reference's drift (the reference's own closure is printed below the table)
align.method start: the reference's first pose is the origin, x its forward direction (yaw only, z up), and the
estimate's first pose is put on the reference's pose at the same stamp (the first pose itself while the robot stands
still), turned about z only; nothing is fitted, so the error is the drift since the start. It needs the reference's
heading: odom or mocap, not gnss.
Prints the table and shows the figure (top view, reference thick black; ATE bars). With save: true (eval.yaml) or
--save it also writes eval_<date>.png and eval_<date>.txt to output_dir; by default it writes nothing. Python 3, numpy, matplotlib.
"""
from __future__ import division, print_function

import argparse
import math
import os
import re
import sys
import time

import numpy as np
import yaml

NAME = "eval_runs"
# the repository's data/runs (this file: <repository>/catkin_ws/src/stereo_vio/scripts)
RUNS = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", "..", "data", "runs"))
REFERENCES = {"odom": "odom.txt", "gnss": "gnss.txt", "mocap": "groundtruth.txt"}
LABELS = {("letvins", "let"): "LET-VINS", ("letvins", "klt"): "VINS-Fusion", ("openvins", "klt"): "OpenVINS",
          ("openvins", "let"): "LET-NET2 + OpenVINS"}


def log(msg, *args):
    sys.stderr.write(NAME + ": " + (msg % args if args else msg) + "\n")


def fail(msg, *args):
    log(msg, *args)
    sys.exit(1)


def need(cfg, path):
    """cfg's value at a dotted path; stops if it is missing (no defaults in code)"""
    node = cfg
    for key in path.split("."):
        if not isinstance(node, dict) or key not in node:
            fail("eval config: %s missing", path)
        node = node[key]
    return node


# ---- geometry ----

def quat_to_rot(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def ypr_to_rot(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz.dot(Ry).dot(Rx)


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def transform(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def umeyama(src, dst, with_scale):
    """(s, R, t) minimising |dst - (s R src + t)|^2 (rows are points)"""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    U, D, Vt = np.linalg.svd(xd.T.dot(xs) / len(src))
    S = np.eye(src.shape[1])
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[-1, -1] = -1
    R = U.dot(S).dot(Vt)
    s = np.trace(np.diag(D).dot(S)) / ((xs ** 2).sum() / len(src)) if with_scale else 1.0
    return s, R, mu_d - s * R.dot(mu_s)


def align(src, dst, method):
    """(s, R (3x3), t) mapping the estimate's points src onto the reference's dst"""
    if method == "posyaw":  # yaw about the gravity axis + translation: the 4 DoF VIO can't observe
        _, R2, t2 = umeyama(src[:, :2], dst[:, :2], False)
        R = np.eye(3)
        R[:2, :2] = R2
        return 1.0, R, np.array([t2[0], t2[1], (dst[:, 2] - src[:, 2]).mean()])
    if method in ("se3", "sim3"):
        return umeyama(src, dst, method == "sim3")
    fail("align.method %s: start, posyaw, se3 or sim3", method)


# ---- files ----

def load_tum(path):
    """(stamps, positions Nx3, rotations Nx3x3) of a TUM file"""
    rows = [l.split() for l in open(path) if l.strip() and not l.startswith("#")]
    if not rows:
        return None
    a = np.array([[float(v) for v in r[:8]] for r in rows])
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], a[:, 1:4], np.array([quat_to_rot(*r[4:8]) for r in a])


def geodetic_to_ecef(lat, lon, h):
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    lat, lon = np.radians(lat), np.radians(lon)
    N = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
    return np.stack([(N + h) * np.cos(lat) * np.cos(lon), (N + h) * np.cos(lat) * np.sin(lon),
                     (N * (1 - e2) + h) * np.sin(lat)], axis=1)


def load_gnss(path, cfg):
    """(stamps, ENU positions Nx3, None) of gnss.txt: the fixes that pass min_status and max_std, in the local
    East-North-Up frame at the first of them"""
    rows = [l.split() for l in open(path) if l.strip() and not l.startswith("#")]
    if not rows:
        return None
    a = np.array([[float(v) for v in r[:8]] for r in rows])
    keep = a[:, 4] >= need(cfg, "gnss.min_status")
    max_std = need(cfg, "gnss.max_std")
    if max_std > 0:  # a fix without a covariance (nan) fails the check
        std_h = np.maximum(a[:, 5], a[:, 6])
        keep &= np.where(np.isnan(std_h), np.inf, std_h) <= max_std
    statuses = ", ".join("%d: %d" % (s, (a[:, 4] == s).sum()) for s in sorted(set(a[:, 4].astype(int))))
    log("%s: %d fixes (status %s), %d kept (min_status %d, max_std %g)", path, len(a), statuses, keep.sum(),
        need(cfg, "gnss.min_status"), max_std)
    a = a[keep]
    if len(a) < 3:
        return None
    a = a[np.argsort(a[:, 0])]
    ecef = geodetic_to_ecef(a[:, 1], a[:, 2], a[:, 3])
    lat0, lon0 = np.radians(a[0, 1]), np.radians(a[0, 2])
    R = np.array([[-math.sin(lon0), math.cos(lon0), 0],
                  [-math.sin(lat0) * math.cos(lon0), -math.sin(lat0) * math.sin(lon0), math.cos(lat0)],
                  [math.cos(lat0) * math.cos(lon0), math.cos(lat0) * math.sin(lon0), math.sin(lat0)]])
    return a[:, 0], (ecef - ecef[0]).dot(R.T), None


def T_base_imu(run_dir, cfg):
    path = os.path.join(run_dir, "camera_frames.yaml")
    if not os.path.isfile(path):
        fail("%s missing (written by vio_start.py at the run's start)", path)
    frames = yaml.safe_load(open(path))
    T_root_imu = np.array(frames["T_root_imu"])
    base = need(cfg, "base_frame")
    if frames["root_frame"] == base:
        return T_root_imu, "%s from /tf_static" % base
    if frames["root_frame"] != need(cfg, "mount.child"):
        fail("%s: the camera's root frame is %s, the mount's child %s", path, frames["root_frame"], cfg["mount"]["child"])
    xyz, ypr = need(cfg, "mount.xyz"), need(cfg, "mount.yaw_pitch_roll")
    T_base_root = transform(ypr_to_rot(*ypr), xyz)
    return T_base_root.dot(T_root_imu), "mount %s -> %s xyz %s ypr %s + /tf_static" % (base, frames["root_frame"],
                                                                                      xyz, ypr)


# ---- evaluation ----

def label_of(run):
    m = re.match(r"^(replay_)?[0-9-]+_(letvins|openvins)_(color|infra1|stereo)_(klt|let)$", run)
    if not m:
        return run
    return "%s %s%s" % (LABELS[(m.group(2), m.group(4))], m.group(3), " (replay)" if m.group(1) else "")


def evaluate(run_dir, cfg, reference, est_file="trajectory.txt"):
    if not os.path.isfile(os.path.join(run_dir, est_file)):
        fail("%s/%s missing", run_dir, est_file)
    est = load_tum(os.path.join(run_dir, est_file))
    if est is None:
        fail("%s/%s is empty: the estimator published no pose", run_dir, est_file)
    ref_path = os.path.join(run_dir, REFERENCES[reference])
    if not os.path.isfile(ref_path):
        fail("%s missing (record it: launch args odom_topic, gnss_topic or mocap_server)", ref_path)
    ref = load_gnss(ref_path, cfg) if reference == "gnss" else load_tum(ref_path)
    if ref is None:
        fail("%s has no usable reference poses", ref_path)

    # the estimate at the reference's point on the robot
    T_bi, mount_note = T_base_imu(run_dir, cfg)
    T_ib = np.linalg.inv(T_bi)
    point_in_base = np.array(need(cfg, "gnss.antenna_in_base")) if reference == "gnss" else np.zeros(3)
    p_in_imu = T_ib[:3, :3].dot(point_in_base) + T_ib[:3, 3]
    t_est = est[0] + need(cfg, "time_offset")
    p_est = est[1] + np.einsum("nij,j->ni", est[2], p_in_imu)

    # the estimate's positions at the reference's stamps, where estimate poses close in time bracket them
    t_ref, p_ref = ref[0], ref[1]
    idx = np.searchsorted(t_est, t_ref)
    ok = (idx > 0) & (idx < len(t_est))
    inside = np.where(ok)[0]
    ok[inside] = (t_est[idx[inside]] - t_est[idx[inside] - 1]) <= need(cfg, "max_gap")
    if ok.sum() < 10:
        fail("%s: only %d reference stamps inside the estimate (%.1f-%.1f s vs %.1f-%.1f s): check time_offset",
             run_dir, ok.sum(), t_est[0], t_est[-1], t_ref[0], t_ref[-1])
    t, g = t_ref[ok], p_ref[ok]
    e = np.stack([np.interp(t, t_est, p_est[:, k]) for k in range(3)], axis=1)

    ref_all, start_note = p_ref, ""
    if need(cfg, "align.method") == "start":
        if ref[2] is None:
            fail("align.method start needs the reference's heading, and %s has none (GNSS): use posyaw", ref_path)
        # the start frame: the reference's first pose is the origin, its heading +x (yaw only, z up)
        yaw0 = yaw_of(ref[2][0])
        S = ypr_to_rot(-yaw0, 0, 0)
        g, ref_all = (g - p_ref[0]).dot(S.T), (p_ref - p_ref[0]).dot(S.T)
        start_note = "start: %s's first pose (x %.3f y %.3f z %.3f, yaw %.1f deg, at %.3f) is the origin, x forward" % (
            REFERENCES[reference], p_ref[0][0], p_ref[0][1], p_ref[0][2], math.degrees(yaw0), t_ref[0])
        # the estimate's first evaluated pose (base_link's) put on the reference's pose at that stamp, about z only
        i0 = int(np.nonzero(ok)[0][0])
        yaw_ref = yaw_of(ref[2][i0]) - yaw0
        yaw_est = np.interp(t[0], t_est, np.unwrap([yaw_of(Ri.dot(T_ib[:3, :3])) for Ri in est[2]]))
        s, R = 1.0, ypr_to_rot(yaw_ref - yaw_est, 0, 0)
        tr = g[0] - R.dot(e[0])
    else:
        first_s = need(cfg, "align.first_s")
        fit = (t - t[0] <= first_s) if first_s > 0 else np.ones(len(t), bool)
        if fit.sum() < 10:
            fail("%s: %d poses in the first %g s, too few to align", run_dir, fit.sum(), first_s)
        s, R, tr = align(e[fit], g[fit], need(cfg, "align.method"))
    e_al = s * e.dot(R.T) + tr
    scale = align(e, g, "sim3")[0]

    dims = {"horizontal": 2, "3d": 3}.get(need(cfg, "errors"))
    if dims is None:
        fail("errors %s: horizontal or 3d", cfg["errors"])
    err = np.linalg.norm((e_al - g)[:, :dims], axis=1)
    closure = np.linalg.norm((e_al[-1] - e_al[0])[:dims])
    ref_closure = np.linalg.norm((g[-1] - g[0])[:dims])
    length = np.linalg.norm(np.diff(g[:, :dims], axis=0), axis=1).sum()
    covered = (t[-1] - t[0]) / (t_ref[-1] - t_ref[0]) if t_ref[-1] > t_ref[0] else 0.0
    return {"t": t, "ref": g, "est": e_al, "ref_all": ref_all, "start_note": start_note, "err": err, "rmse": math.sqrt((err ** 2).mean()),
            "mean": err.mean(), "max": err.max(), "final": err[-1], "length": length,
            "drift": 100.0 * err[-1] / length if length > 0 else float("nan"), "scale": scale, "n": len(t),
            "duration": t[-1] - t[0], "covered": covered, "mount": mount_note, "ref_span": (t_ref[0], t_ref[-1]),
            "start": t[0], "closure": closure, "ref_closure": ref_closure}


def plot(results, labels, cfg, reference, png):
    import matplotlib
    if not (need(cfg, "show") and os.environ.get("DISPLAY")):
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = need(cfg, "colors")
    fig, (ax, bar) = plt.subplots(1, 2, figsize=(12, 6.5), gridspec_kw={"width_ratios": [3, 1]})
    r0 = results[0]
    start = cfg["align"]["method"] == "start"
    ref_xy = r0["ref_all"] if start else r0["ref"]  # start: the whole reference, from its first pose
    ax.plot(ref_xy[:, 0], ref_xy[:, 1], "-", color="black", lw=2.2, zorder=1, label="%s (reference)" % reference)
    for i, (r, lab) in enumerate(zip(results, labels)):
        c = colors[i % len(colors)]
        ax.plot(r["est"][:, 0], r["est"][:, 1], "-", color=c, lw=0.9, zorder=2,
                label="%s: ATE %.3f m, drift %.2f %%" % (lab, r["rmse"], r["drift"]))
        bar.bar(i, r["rmse"], color=c)
    ax.plot(ref_xy[0, 0], ref_xy[0, 1], "s" if start else "o", color="black", ms=6 if start else 5, zorder=3)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x [m]: forward at the reference's first pose" if start else "x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True, alpha=0.3)
    if start:
        ax.set_title("top view from the reference's first pose (both start there, nothing fitted)")
    else:
        ax.set_title("top view, aligned %s%s" % (cfg["align"]["method"], " on the first %g s" % cfg["align"]["first_s"]
                                                   if cfg["align"]["first_s"] > 0 else ""))
    bar.set_xticks(range(len(results)))
    bar.set_xticklabels([str(i + 1) for i in range(len(results))])
    bar.set_ylabel("ATE RMSE (%s) [m]" % cfg["errors"])
    bar.set_title("ATE vs %s" % reference)
    bar.grid(True, axis="y", alpha=0.3)
    handles, names = ax.get_legend_handles_labels()
    fig.legend(handles, names, loc="lower center", ncol=2, fontsize=9, frameon=False)
    fig.suptitle(cfg["title"] or ", ".join(labels))
    fig.tight_layout(rect=(0, 0.06 + 0.035 * ((len(results) + 2) // 2), 1, 0.95))
    if png:
        fig.savefig(png, dpi=need(cfg, "dpi"))
        log("wrote %s", png)
    if need(cfg, "show") and os.environ.get("DISPLAY"):
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--config", required=True)
    ap.add_argument("--reference", choices=sorted(REFERENCES), help="overrides the config's reference")
    ap.add_argument("--max-gap", type=float, help="overrides the config's max_gap [s] (keyframe trajectories)")
    ap.add_argument("--save", action="store_true", help="write eval_<date>.png/.txt to output_dir (as save: true)")
    ap.add_argument("--dry-run", action="store_true", help="evaluate and print, write and show nothing")
    ap.add_argument("runs", nargs="+", metavar="RUN[:FILE]")
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    if a.max_gap is not None:
        cfg["max_gap"] = a.max_gap
    for key in ("reference", "base_frame", "mount.child", "mount.xyz", "mount.yaw_pitch_roll", "gnss.antenna_in_base",
                "gnss.min_status", "gnss.max_std", "time_offset", "max_gap", "align.method", "align.first_s", "errors",
                "save", "output_dir", "title", "dpi", "show", "colors"):
        need(cfg, key)
    reference = a.reference or cfg["reference"]
    if reference not in REFERENCES:
        fail("reference %s: %s", reference, ", ".join(sorted(REFERENCES)))

    specs = []  # (run folder, trajectory file)
    for r in a.runs:
        run, _, est_file = r.partition(":")
        specs.append((run if os.path.isdir(run) else os.path.join(RUNS, run.rstrip("/")), est_file or "trajectory.txt"))
    run_dirs = [d for d, _ in specs]
    for d in run_dirs:
        if not os.path.isdir(d):
            fail("run %s not found (a folder name in %s or a path)", d, RUNS)
    extra = lambda f: "" if f == "trajectory.txt" else ":" + f  # noqa: E731
    names = [os.path.basename(d.rstrip("/")) + extra(f) for d, f in specs]
    tags = {"trajectory_rect.txt": " + loop closure", "trajectory_loop.txt": " + loop (keyframes, final)",
            "trajectory_keyframes.txt": " (keyframes)"}
    labels = ["%d %s%s" % (i + 1, label_of(os.path.basename(d.rstrip("/"))), tags.get(f, extra(f)))
              for i, (d, f) in enumerate(specs)]
    results = [evaluate(d, cfg, reference, f) for d, f in specs]
    spans = [r["ref_span"] for r in results]
    if any(abs(s[0] - spans[0][0]) > 1.0 or abs(s[1] - spans[0][1]) > 1.0 for s in spans):
        log("WARNING: the runs' references cover different times (different drives?): each run is aligned to its own, "
            "the figure draws the first run's. For a like-for-like comparison, replay one recorded run.bag")

    width = max(40, max(len(n) for n in names))
    head = "%-3s %-*s %8s %8s %8s %8s %8s %9s %7s %6s %7s %8s" % ("#", width, "run", "ATE_rmse", "mean", "max", "final",
                                                              "drift_%", "length_m", "scale", "cover", "poses",
                                                              "closure")
    lines = [head]
    for i, (n, r) in enumerate(zip(names, results)):
        lines.append("%-3d %-*s %8.3f %8.3f %8.3f %8.3f %8.2f %9.1f %7.3f %5.0f%% %7d %8.3f" % (
            i + 1, width, n, r["rmse"], r["mean"], r["max"], r["final"], r["drift"], r["length"], r["scale"],
            100 * r["covered"], r["n"], r["closure"]))
    notes = ["reference %s; errors %s; aligned %s%s; time_offset %g s; scale: Sim3 fit on the whole run; cover: share "
             "of the reference's time span the estimate covers" % (reference, cfg["errors"], cfg["align"]["method"],
                                                                 " on the first %g s" % cfg["align"]["first_s"]
                                                                 if cfg["align"]["first_s"] > 0 and
                                                                 cfg["align"]["method"] != "start" else "",
                                                                 cfg["time_offset"])]
    if results[0]["start_note"]:
        notes.append(results[0]["start_note"] + "; each estimate starts on the reference's pose at its first stamp: " +
                     ", ".join("%d at +%.1f s" % (i + 1, r["start"] - r["ref_span"][0]) for i, r in enumerate(results)))
    notes.append("closure: first to last evaluated position [m] (%s); the reference's over the same stamps: %s" % (
        cfg["errors"], ", ".join("%d %.3f" % (i + 1, r["ref_closure"]) for i, r in enumerate(results))))
    notes += ["%d: %s" % (i + 1, r["mount"]) for i, r in enumerate(results)]
    table = "\n".join(lines + [""] + notes) + "\n"
    print(table)
    if a.dry_run:
        return
    if not (a.save or cfg["save"]):
        if cfg["show"] and os.environ.get("DISPLAY"):
            plot(results, labels, cfg, reference, None)
        return
    out = os.path.join(os.path.dirname(os.path.abspath(a.config)), need(cfg, "output_dir"))  # relative: to the config
    if not os.path.isdir(out):
        os.makedirs(out)
    stem = os.path.join(out, "eval_" + time.strftime("%Y-%m-%d-%H-%M-%S"))
    with open(stem + ".txt", "w") as f:
        f.write("# eval_runs.py %s\n# runs: %s\n" % (" ".join(sys.argv[1:]), " ".join(run_dirs)))
        f.write(table)
    log("wrote %s.txt", stem)
    plot(results, labels, cfg, reference, stem + ".png")


if __name__ == "__main__":
    main()
