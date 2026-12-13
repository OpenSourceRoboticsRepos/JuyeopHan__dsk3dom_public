# CLAUDE.md

## What this is

DS-K3DOM (Han, Min, Chae, Jeong, Choi; ICRA 2023): 3-D dynamic occupancy mapping that
combines a particle-based dynamic grid (DS-PHD/MIB style) with kernel inference (K3DOM) and
Dempster-Shafer evidential masses (free / static / dynamic / occupied / all). It is a ROS 1
catkin package (`ds_k3dom`) whose core runs as CUDA kernels. Extended from
youngjae-min/k3dom. The repo also contains the two baselines of the paper (`k3dom_node`,
`dsphdmib_node`).

## Build

Catkin package, ROS Noetic era (C++14, CUDA language in CMake, `CMakeLists.txt` hard-codes
`/usr/local/cuda/bin/nvcc`). Deps: roscpp, pcl_ros, tf, tf2_ros, nav_msgs,
visualization_msgs, message_filters, GLM, OpenGL (linked, not really used), optional OpenCV.

```
cd ~/catkin_ws/src && git clone https://github.com/JuyeopHan/dsk3dom_public.git
cd ~/catkin_ws && catkin_make -DCMAKE_CUDA_FLAGS="-gencode arch=compute_86,code=sm_86"
```

## Run

- `roslaunch ds_k3dom ds_k3dom_demo.launch` — simulation (`data/complex.bag`), with RViz.
- `roslaunch ds_k3dom ds_k3dom_exp.launch` — indoor experiment (`data/experiment.bag`).
- args: `method:=ds_k3dom|k3dom|dsphdmib`, `dataset:=complex|experiment|simple|...`,
  `rate_factor` (0.3), `bag_dir`.

`data/*.bag` are **Git LFS** files (153 MB / 260 MB); a plain clone gets 134-byte pointers.
Use `git lfs pull` or `docker/fetch_data.sh <dir>`.

## Architecture

- `src/<method>/<method>_node.cpp`: ROS node. Synchronises `/velodyne_points`
  (PointCloud2) and `/pose` (PoseStamped), transforms the cloud into a local map frame,
  voxel-downsamples it, samples free points along beams, builds KD-trees (`src/common/KDTree.cpp`)
  and calls `DOM::updateGrid`. Publishes `/occupied_cells_vis_array` (MarkerArray, colour
  g = pignistic static, b = pignistic dynamic) and optionally `/map_data` (`do_eval`).
- `src/common/dom.cu` + `src/common/kernel/*.cu`: particle filter steps (ego-motion
  compensation, predict, particle→grid, persistent update, birth, moments, resampling).
- `src/ds_k3dom/`: DS-K3DOM mass update (kernel inference of Dempster-Shafer masses) and
  new-particle initialisation; `src/k3dom/`, `src/dsphdmib/`: baselines.
- `config/<method>.yaml` (algorithm params, 2 M particles) + `config/<dataset>.yaml` (grid size).
- `src/tf2pose_node.cpp`: helper turning `/tf` world→base_link into `/pose`.

## Docker (replication)

- `Dockerfile`: `nvidia/cuda:11.1.1-devel-ubuntu20.04` + ROS Noetic from packages.ros.org,
  catkin_make with `-gencode` for `CUDA_ARCH` (build arg, default 86), complex.bag fetched
  into `/opt/dsk3dom_data` at build time, non-root user `dsk3dom`.
- `docker/run_demo.sh` (default CMD): headless `docker/demo.launch` (no RViz, bag limited to
  `DURATION` s) + `docker/demo_monitor.py`, which prints per-frame occupied/dynamic/static
  cell counts and `[demo] RESULT: PASS|FAIL`. Env: `METHOD`, `DATASET`, `DURATION`, `RATE`, `OUT_DIR`.
- `docker/fetch_data.sh`: downloads the LFS bags through GitHub's LFS batch API (sha256 checked).
- Needs a GPU: `docker run --rm --gpus all osrr/juyeophan__dsk3dom_public:demo`. There is no CPU path.
