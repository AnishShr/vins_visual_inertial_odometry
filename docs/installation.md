# Installation

On the Jackal laptop: Ubuntu 20.04, ROS Noetic (`ros-noetic-desktop` or `-desktop-full`), NVIDIA RTX 3080 with
CUDA 12.4. Everything below is a native build on that machine.

The short way is one command, after cloning (steps 1 and 3):

```bash
./setup_workspace.py --config setup.yaml          # check -> sources -> onnxruntime -> build
./setup_workspace.py --config setup.yaml --dry-run   # what it would do, changing nothing
```

`setup.yaml` says what each step uses (apt packages, submodules and patches, the ONNX Runtime download, catkin
arguments). The sections below explain each step and how to do it by hand.

## 1. Clone, with the submodules

```bash
git clone --recursive git@github.com:AnishShr/vins_visual_inertial_odometry.git
cd vins_visual_inertial_odometry
```

Already cloned without `--recursive`: `git submodule update --init`. The submodules are OpenVINS v2.7
(`catkin_ws/src/open_vins`) and LET-NET2 (`catkin_ws/src/LET-NET2`); see the README.

## 2. System packages (`check`)

```bash
./setup_workspace.py --config setup.yaml check
```

It lists the missing apt packages with the `sudo apt install ...` line to run (it runs no sudo itself), the missing
Python modules, and whether LET-NET2 can use the GPU yet. The packages (`setup.yaml` `apt:`):

```bash
sudo apt install git python3-catkin-tools python-is-python3 python3-yaml python3-numpy python3-matplotlib \
  python3-opencv libceres-dev libeigen3-dev libgoogle-glog-dev libboost-system-dev libboost-filesystem-dev \
  libboost-thread-dev libboost-date-time-dev ros-noetic-cv-bridge ros-noetic-image-transport \
  ros-noetic-compressed-image-transport ros-noetic-tf ros-noetic-tf2-ros ros-noetic-rosbag
```

`python-is-python3` is needed because the scripts start with `#!/usr/bin/env python`. Optional:
`ros-noetic-vrpn-client-ros` for motion-capture ground truth (launch arg `mocap_server`).

## 3. Python packages

```bash
python3 -m pip install --user -r requirements.txt
```

numpy, PyYAML and matplotlib. On Ubuntu 20.04 apt already provides them, so this normally installs nothing. `cv2` comes
from apt (`python3-opencv`, the OpenCV that ROS's cv_bridge uses), and the ROS Python packages (rospy, rosbag, tf2_ros)
come with ROS Noetic.

## 4. Patch the submodules (`sources`)

```bash
./setup_workspace.py --config setup.yaml sources
```

It runs `git submodule update --init`, then applies `catkin_ws/src/jackal_vio/patches/` to LET-NET2 in this order and
copies the model:

| patch | what it does |
|---|---|
| `letvins_ros1.patch` | LET-VINS as the catkin package `let_vins`, LET-NET2 in ONNX Runtime (CPU or GPU) instead of TensorRT |
| `letvins_loop_fusion.patch` | `loop_fusion` builds and works behind OpenVINS or LET-VINS |
| `letvins_noetic.patch` | `camera_models` with OpenCV 4 |
| `models/letnet2_desc.onnx` | copied to `LET-NET2/weight/` (LET-NET2's `weight/letnet2.pth` exported to ONNX) |

By hand:

```bash
git submodule update --init
cd catkin_ws/src/LET-NET2
git apply ../jackal_vio/patches/letvins_ros1.patch ../jackal_vio/patches/letvins_loop_fusion.patch \
  ../jackal_vio/patches/letvins_noetic.patch
cp ../jackal_vio/models/letnet2_desc.onnx weight/
cd ../../..
```

OpenVINS is used as it is.

## 5. ONNX Runtime with GPU support (`onnxruntime`)

LET-NET2 (in LET-VINS, and in OpenVINS with `front_end:=let`) runs in **ONNX Runtime's C++ library**. The build needs
its headers and `libonnxruntime.so` in one folder, passed to CMake as `-DONNXRUNTIME_ROOTDIR=<folder>`.

### In general

1. **Take the GPU build of the C/C++ library**, not the Python package: `pip install onnxruntime-gpu` installs a Python
   module only, with no C++ headers or `libonnxruntime.so` to link against. Microsoft publishes the library as
   - `onnxruntime-linux-x64-gpu-<version>.tgz` on the GitHub releases page (already in `include/` and `lib/`), or
   - the NuGet package `Microsoft.ML.OnnxRuntime.Gpu.Linux` (a zip: headers in `buildTransitive/native/include/`,
     libraries in `runtimes/linux-x64/native/`).

   The GPU build also runs on the CPU, so one download covers both.
2. **Put it in one folder** with `include/` (the `onnxruntime_*.h` headers) and `lib/` (`libonnxruntime.so`,
   `libonnxruntime_providers_shared.so`, `libonnxruntime_providers_cuda.so`). `libonnxruntime.so`'s soname is
   `libonnxruntime.so.1`: if the package has no file of that name, add a link to `libonnxruntime.so`.
3. **Build against it**: `-DONNXRUNTIME_ROOTDIR=<folder>`. `let_vins` links it by its full path (RPATH), so no
   `LD_LIBRARY_PATH` is needed for ONNX Runtime itself.
4. **For the GPU at run time**, the CUDA provider (`libonnxruntime_providers_cuda.so`) needs the CUDA 12 runtime
   libraries (cudart, cuBLAS, cuBLASLt, cuFFT, cuRAND) and cuDNN 9 on the library path. ONNX Runtime's CUDA 12 builds
   work with any CUDA 12.x and cuDNN 9.x, so CUDA 12.4 is fine. Check:

   ```bash
   ldd <folder>/lib/libonnxruntime_providers_cuda.so | grep "not found"     # no output: ready
   ```

   Then choose the GPU in the config (`let_device: "cuda"`, see [configuration.md](configuration.md)).

### What was done on the Jackal laptop

ONNX Runtime **1.22.0, GPU build**. The GitHub release download returned 404 (2026-11-30:
github.com/microsoft/onnxruntime answered 404 for everything), so the same build was taken from **NuGet**. On the
Jackal laptop the workspace was then in `~/jackal_vio` (the same layout as this repository: `catkin_ws/` and the ONNX
Runtime folder side by side); with this repository, run it in the repository's folder instead:

```bash
cd ~/jackal_vio
wget -O ort.nupkg https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime.gpu.linux/1.22.0/microsoft.ml.onnxruntime.gpu.linux.1.22.0.nupkg
python3 -m zipfile -e ort.nupkg ort_tmp     # a .nupkg is a zip (227 MB)
ORT=onnxruntime-linux-x64-gpu-1.22.0 && mkdir -p $ORT/include $ORT/lib
cp ort_tmp/buildTransitive/native/include/*.h $ORT/include/
cp ort_tmp/runtimes/linux-x64/native/*.so $ORT/lib/
ln -sf libonnxruntime.so $ORT/lib/libonnxruntime.so.1      # its soname
rm -rf ort_tmp ort.nupkg
```

`./setup_workspace.py --config setup.yaml onnxruntime` does exactly this (`setup.yaml` `onnxruntime:`) and then
reports whether the GPU libraries are found. The library needs glibc 2.27 and GLIBCXX 3.4.22 at most; Ubuntu 20.04 has
2.31 and 3.4.28.

Then the workspace was built with that folder (`export PATH=/usr/bin:$PATH` first, see troubleshooting):

```bash
cd ~/jackal_vio/catkin_ws
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DENABLE_ARUCO_TAGS=OFF \
  -DONNXRUNTIME_ROOTDIR=$HOME/jackal_vio/onnxruntime-linux-x64-gpu-1.22.0
catkin build ov_msckf let_vins loop_fusion jackal_vio
```

LET-VINS ran with LET-NET2 on the CPU first (`let_device: "cpu"`, the default). The check and the fixes for running it
on the RTX 3080:

```bash
ldd onnxruntime-linux-x64-gpu-1.22.0/lib/libonnxruntime_providers_cuda.so | grep "not found"
#   libcublas* / libcudart* / libcufft* / libcurand* not found: the CUDA 12.4 libraries aren't on the library path:
export LD_LIBRARY_PATH=/usr/local/cuda-12.4/lib64:$LD_LIBRARY_PATH      # in the terminal that launches
#   libcudnn.so.9 not found: install cuDNN 9 for CUDA 12 (NVIDIA's CUDA apt repository):
sudo apt install libcudnn9-cuda-12
```

and `let_device: "cuda"` in `catkin_ws/src/jackal_vio/config/letvins.yaml`. The run's log then says
`LET-NET2 model ... on cuda`, and `nvidia-smi` lists `let_vins_node`.

## 6. Build (`build`)

```bash
./setup_workspace.py --config setup.yaml build
source catkin_ws/devel/setup.bash             # in every terminal that runs it
```

By hand (the same):

```bash
export PATH=/usr/bin:$PATH                    # see docs/troubleshooting.md (Boost::system "/include")
source /opt/ros/noetic/setup.bash
cd catkin_ws
catkin init
catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release -DENABLE_ARUCO_TAGS=OFF \
  -DONNXRUNTIME_ROOTDIR=$(cd .. && pwd)/onnxruntime-linux-x64-gpu-1.22.0
catkin build ov_msckf let_vins loop_fusion jackal_vio
```

`ENABLE_ARUCO_TAGS=OFF`: OpenVINS without OpenCV contrib (the config has `use_aruco: false`). `catkin build` of these
four packages builds what they need (`ov_core`, `ov_init`, `camera_models`); OpenVINS's `ov_eval` and `ov_data` aren't
needed.

## 7. Updating

```bash
git pull && git submodule update --init
```

- Changes to `jackal_vio`'s launch files, configs or scripts: nothing to rebuild; they are read at each launch.
- Changes to the patches: `setup_workspace.py sources` stops and says so. Reset LET-NET2 (README, "Third-party code"),
  then run `sources build`.
- Your own config edits (e.g. `let_device: "cuda"`) are files in git: `git stash` before pulling and `git stash pop`
  after, or commit them.
