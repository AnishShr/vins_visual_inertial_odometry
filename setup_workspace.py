#!/usr/bin/env python3
"""Sets up this repository's catkin workspace on Ubuntu 20.04 + ROS Noetic, as setup.yaml says:

  check        lists the missing apt packages (with the apt command; runs no sudo) and Python modules
  sources      initialises the submodules (OpenVINS, LET-NET2 at their pinned commits) and applies this repository's
               patches to LET-NET2 (LET-VINS on ROS Noetic, loop closure); a patched submodule is left as it is
  onnxruntime  downloads ONNX Runtime (GPU build, runs on the CPU too) for LET-NET2 into include/ and lib/, and
               reports whether the GPU libraries it needs are there
  build        catkin config (extend, cmake args, ONNXRUNTIME_ROOTDIR) and catkin build of the packages

  ./setup_workspace.py --config setup.yaml [--dry-run] [check|sources|onnxruntime|build ...]   (no step: all, in order)

--dry-run prints what it would do and changes nothing (check still looks). Python 3, PyYAML.
"""
import argparse
import hashlib
import os
import shlex
import subprocess
import sys
import urllib.request
import zipfile

import yaml

STEPS = ("check", "sources", "onnxruntime", "build")
STAMP = ".stereo_vio_patched"  # in a patched submodule: the patches and files applied, with their sha256


def sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def log(msg):
    print("\033[1;36m[setup]\033[0m " + msg, flush=True)


def fail(msg):
    print("\033[1;31m[setup] " + msg + "\033[0m", file=sys.stderr, flush=True)
    sys.exit(1)


class Setup(object):
    def __init__(self, config, dry_run):
        self.config = os.path.abspath(config)
        self.root = os.path.dirname(self.config)
        self.cfg = yaml.safe_load(open(self.config))
        self.dry = dry_run

    def need(self, path):
        node = self.cfg
        for key in path.split("."):
            if not isinstance(node, dict) or key not in node:
                fail("%s: %s missing" % (self.config, path))
            node = node[key]
        return node

    def path(self, rel):
        return os.path.join(self.root, rel)

    def run(self, cmd, env=None):
        print("\033[2m+ %s\033[0m" % " ".join(shlex.quote(c) for c in cmd), flush=True)
        if not self.dry:
            if subprocess.run(cmd, env=env).returncode != 0:
                fail("failed: %s" % " ".join(cmd))

    def ros_bash(self, script):
        """bash -c with ROS sourced"""
        return ["bash", "-c", "source %s && %s" % (shlex.quote(os.path.join(self.need("catkin.extend"), "setup.bash")),
                                                    script)]

    # ---------------------------------------------------------------------------------------------------- check
    def check(self):
        extend = self.need("catkin.extend")
        if not os.path.isfile(os.path.join(extend, "setup.bash")):
            fail("no ROS at %s (setup.yaml catkin.extend): install ROS Noetic first" % extend)
        missing = []
        for pkg in self.need("apt"):
            out = subprocess.run(["dpkg-query", "-W", "-f=${Status}", pkg], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, universal_newlines=True).stdout
            if out.strip() != "install ok installed":
                missing.append(pkg)
        modules = self.need("python_modules")
        probe = ("import importlib.util, sys; "
                 "print(' '.join(m for m in sys.argv[1:] if importlib.util.find_spec(m) is None))")
        out = subprocess.run(self.ros_bash("python3 -c %s %s" % (shlex.quote(probe), " ".join(modules))),
                             stdout=subprocess.PIPE, universal_newlines=True).stdout.split()
        if missing:
            log("missing apt packages: sudo apt install " + " ".join(missing))
        else:
            log("apt: all %d packages installed" % len(self.need("apt")))
        if out:
            log("missing Python modules: %s (python3 -m pip install --user -r requirements.txt; ROS ones: apt)"
                % " ".join(out))
        else:
            log("Python: all %d modules found" % len(modules))
        self.gpu_report()
        if (missing or out) and not self.dry:
            fail("install the missing packages, then run this again")

    def gpu_report(self):
        cuda = os.path.join(self.path(self.need("onnxruntime.dir")), "lib", "libonnxruntime_providers_cuda.so")
        if not os.path.isfile(cuda):
            return
        out = subprocess.run(["ldd", cuda], stdout=subprocess.PIPE, universal_newlines=True).stdout
        lost = sorted({line.split()[0] for line in out.splitlines() if "not found" in line})
        if lost:
            log("LET-NET2 is set to the GPU (let_device: cuda, the default), but the GPU libraries are missing: %s "
                "(CUDA 12 runtime libraries on the library path and cuDNN 9; see docs/configuration.md). Install them, "
                "or set let_device: \"cpu\" in config/letvins.yaml." % " ".join(lost))
        else:
            log("LET-NET2 can run on the GPU (let_device: cuda, the default)")

    # -------------------------------------------------------------------------------------------------- sources
    def sources(self):
        for s in self.need("sources"):
            for key in ("path", "patches", "files"):
                if key not in s:
                    fail("%s: a source has no %s" % (self.config, key))
            dest = self.path(s["path"])
            self.run(["git", "-C", self.root, "submodule", "update", "--init", s["path"]])
            if not s["patches"] and not s["files"]:
                continue
            stamp = os.path.join(dest, STAMP)
            applied = "".join("%s %s\n" % (p, sha256(self.path(p))) for p in s["patches"]) + "".join(
                "%s %s -> %s\n" % (sha256(self.path(h)), h, t) for h, t in sorted(s["files"].items()))
            reset = "git -C %s reset --hard && git -C %s clean -fdx" % (s["path"], s["path"])
            if os.path.isfile(stamp):
                if open(stamp).read() == applied:
                    log("%s: patched already" % s["path"])
                    continue
                fail("%s was patched with other patches or other versions of them (%s): reset it (%s), then "
                     "run sources again"
                     % (s["path"], STAMP, reset))
            if not self.dry:
                dirty = subprocess.run(["git", "-C", dest, "status", "--porcelain"], stdout=subprocess.PIPE,
                                       universal_newlines=True).stdout.strip()
                if dirty:
                    fail("%s has local changes and no %s: reset it (%s), then run sources again"
                         % (s["path"], STAMP, reset))
            for patch in s["patches"]:
                self.run(["git", "-C", dest, "apply", "--whitespace=nowarn", self.path(patch)])
            for here, there in sorted(s["files"].items()):
                self.run(["cp", self.path(here), os.path.join(dest, there)])
            if not self.dry:
                with open(stamp, "w") as f:
                    f.write(applied)
            log("%s: %d patches applied, %d files copied" % (s["path"], len(s["patches"]), len(s["files"])))

    # ---------------------------------------------------------------------------------------------- onnxruntime
    def onnxruntime(self):
        d = self.path(self.need("onnxruntime.dir"))
        inc, lib = os.path.join(d, "include"), os.path.join(d, "lib")
        if os.path.isfile(os.path.join(inc, "onnxruntime_cxx_api.h")) and os.path.isfile(
                os.path.join(lib, "libonnxruntime.so")):
            log("ONNX Runtime: %s is already there" % d)
            self.gpu_report()
            return
        url = self.need("onnxruntime.url")
        inc_prefix, lib_prefix = self.need("onnxruntime.include"), self.need("onnxruntime.lib")
        soname = self.need("onnxruntime.soname")
        log("ONNX Runtime: %s -> %s" % (url, d))
        if self.dry:
            return
        os.makedirs(inc, exist_ok=True)
        os.makedirs(lib, exist_ok=True)
        part = d + ".nupkg.part"
        with urllib.request.urlopen(url) as r, open(part, "wb") as f:
            total, done, shown = int(r.headers.get("Content-Length", 0)), 0, -1
            while True:
                chunk = r.read(1 << 20)
                if not chunk:
                    break
                f.write(chunk)
                done += len(chunk)
                if total and done * 10 // total != shown:
                    shown = done * 10 // total
                    log("  %3d %% of %d MB" % (100 * done // total, total >> 20))
        n = 0
        with zipfile.ZipFile(part) as z:
            for info in z.infolist():
                name = info.filename
                for prefix, out, ext in ((inc_prefix, inc, ".h"), (lib_prefix, lib, ".so")):
                    if name.startswith(prefix) and name.endswith(ext) and "/" not in name[len(prefix):]:
                        with z.open(info) as src, open(os.path.join(out, os.path.basename(name)), "wb") as dst:
                            dst.write(src.read())
                        n += 1
        os.remove(part)
        if not os.path.isfile(os.path.join(lib, "libonnxruntime.so")):
            fail("%s has no %slibonnxruntime.so" % (url, lib_prefix))
        link = os.path.join(lib, soname)
        if not os.path.lexists(link):
            os.symlink("libonnxruntime.so", link)
        log("ONNX Runtime: %d files in %s" % (n, d))
        self.gpu_report()

    # ---------------------------------------------------------------------------------------------------- build
    def build(self):
        ws = self.path(self.need("workspace"))
        ort = self.path(self.need("onnxruntime.dir"))
        cmake = list(self.need("catkin.cmake_args")) + ["-DONNXRUNTIME_ROOTDIR=" + ort]
        packages = self.need("catkin.packages")
        env = dict(os.environ)
        # /usr/bin first: run as /bin/cmake (/bin before /usr/bin in PATH; /bin is a link to /usr/bin), CMake takes /
        # as its prefix and finds Boost's config through /lib with the include path /include, which doesn't exist
        env["PATH"] = "/usr/bin:" + env.get("PATH", "")
        script = ("cd %s && { [ -d .catkin_tools ] || catkin init; } && catkin config --extend %s --cmake-args %s "
                  "&& catkin build --summarize %s" % (shlex.quote(ws), shlex.quote(self.need("catkin.extend")),
                                                      " ".join(shlex.quote(c) for c in cmake),
                                                      " ".join(shlex.quote(p) for p in packages)))
        self.run(self.ros_bash(script), env=env)
        if not self.dry:
            log("built; in each terminal: source %s" % os.path.join(ws, "devel", "setup.bash"))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--config", required=True, help="setup.yaml")
    ap.add_argument("--dry-run", action="store_true", help="print what it would do, change nothing")
    ap.add_argument("steps", nargs="*", metavar="STEP", help="check, sources, onnxruntime, build (none: all, in order)")
    a = ap.parse_args()
    for step in a.steps:
        if step not in STEPS:
            ap.error("unknown step %s: %s" % (step, ", ".join(STEPS)))
    setup = Setup(a.config, a.dry_run)
    for step in [s for s in STEPS if s in (a.steps or STEPS)]:
        log("--- %s" % step)
        getattr(setup, step)()


if __name__ == "__main__":
    main()
