<h1 align="center">LIO-DPC: Accurate and Fast LiDAR-Inertial<br>Odometry with Dynamic Pose Chain</h1>

<p align="center"><strong>DAC 2025</strong></p>

<p align="center"><strong>
  <a href="https://github.com/YuexinMu"> Yuexin Mu</a>, Ao Ren, Duo Liu et al.
</strong></p>

<p align="center"><strong>Chongqing University, Chongqing, China</strong></p>

<p align="center"><strong>
  <a href="https://doi.org/10.1109/DAC63849.2025.11345708">Paper</a> |
  <a href="https://github.com/YuexinMu/lio_dpc">Code</a> |
  <a href="#experimental-results">Results</a> |
  <a href="#environment">Installation</a> |
  <a href="#quick-start">Quick Start</a> |
  <a href="#citation">Citation</a>
</strong></p>

## Overview

<p align="center">
  <img src="doc/overview.png" alt="Overview of LIO-DPC: LiDAR-inertial filtering, dynamic pose chain optimization, and loop sparsification" width="100%">
</p>

**LIO-DPC** combines LiDAR-inertial filtering with asynchronous local pose graph optimization. A dynamic pose chain connects consecutive keyframes through relative poses. When a loop is detected, the system optimizes the corresponding local interval, updates its relative poses, and propagates the correction along the chain while the filtering frontend continues processing incoming measurements.

The framework has three main components:

- **LiDAR-inertial frontend** performs IMU propagation, scan undistortion, iterative filtering, and local map updates, with a choice of ikd-tree or iVox for nearest-neighbor search.
- **Dynamic pose chain** maintains relative poses and applies local graph corrections without interrupting the filtering frontend.
- **Loop sparsification** selects representative loop constraints using their temporal extent and NDT registration scores, reducing redundant graph optimizations.

## Experimental Results

### Accuracy

The following results are reported in **Table II of the [paper](https://doi.org/10.1109/DAC63849.2025.11345708)**. The metric is the RMSE of absolute translational error over the entire trajectory, in **meters (↓)**. The evaluation covers 13 sequences from UTBM, URBAN, NCLT, and the LIO-SAM dataset. Bold values indicate the best result in each sequence.

| Dataset | Sequence | FAST-LIO2 | FASTER-LIO | LILI-OM | LIO-SAM | **LIO-DPC** |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| UTBM | utbm1 (20180719) | 15.15 | 16.93 | 10.89 | − | **3.36** |
| UTBM | utbm2 (20180717) | 12.61 | 13.30 | 12.66 | − | **3.53** |
| UTBM | utbm3 (20180713) | 12.80 | 14.15 | 12.94 | − | **3.32** |
| UTBM | utbm4 (20190418) | 10.11 | 10.19 | 11.68 | − | **2.50** |
| URBAN | urban1 (20190428) | 4.28 | 4.33 | 35.51 | 1.16 | **0.86** |
| URBAN | urban2 (20210517) | 7.81 | 8.66 | 7.58 | 6.12 | **4.08** |
| URBAN | urban3 (20210521) | 6.01 | 6.49 | 5.70 | 4.62 | **4.01** |
| NCLT | nclt1 (20120115) | 1.89 | 2.06 | × | × | **1.88** |
| NCLT | nclt2 (20120429) | 1.56 | 1.34 | × | × | **1.30** |
| NCLT | nclt3 (20120511) | 2.51 | 2.27 | × | × | **1.41** |
| NCLT | nclt4 (20120615) | 2.00 | 1.79 | × | × | **1.57** |
| NCLT | nclt5 (20130110) | 0.89 | 0.93 | 2.14 | 4.98 | **0.85** |
| LIO-SAM | liosam1 (park) | 0.53 | 0.52 | 21.86 | 0.54 | **0.44** |

**−**: LIO-SAM could not run on UTBM because attitude quaternion data were unavailable. **×**: algorithm failure due to significant drift. Sequence names follow Table I of the paper.

### Trajectory Comparison

<p align="center">
  <img src="doc/traj.png" alt="UTBM trajectory comparison of LIO-DPC, FASTER-LIO, and FAST-LIO2 against ground truth, with two enlarged views" width="100%">
</p>

<p align="center"><em>Trajectory comparison on UTBM. Dashed lines show ground truth; solid lines show the estimated trajectories. Enlarged views highlight the drift reduction achieved by LIO-DPC.</em></p>

These results are reported from the paper's experiments.

## Repository Structure

```text
lio_dpc/                        # ROS package and repository root
├── CMakeLists.txt
├── package.xml
├── README.md
├── cmake/
├── config/
├── doc/                        # Overview and trajectory comparison figures
├── include/lio_dpc/
├── launch/
└── src/
```

## Environment

The current implementation has been built and run with:

| Component | Environment / requirement |
| --- | --- |
| Operating system | Ubuntu 20.04 |
| ROS | ROS 1 Noetic |
| Compiler | GCC 9 with C++17 support |
| CMake | 3.14 or newer |
| Build tool | catkin_tools |

The main dependencies are Eigen, PCL, Sophus, glog, gflags, TBB, Boost, SuiteSparse, and [simple_lio](https://github.com/YuexinMu/simple_lio) (>= 0.1.0). ROS Noetic should already be installed and its package repositories configured.

### Installation

Install the build tools:

```bash
sudo apt-get update
sudo apt-get install -y \
  build-essential cmake git python3-catkin-tools python3-rosdep \
  libblas-dev liblapack-dev
```

Clone the project and its ROS dependency into a catkin workspace:

```bash
mkdir -p ~/lio_dpc_ws/src
cd ~/lio_dpc_ws/src
git clone https://github.com/YuexinMu/simple_lio.git
git clone https://github.com/YuexinMu/lio_dpc.git
cd ~/lio_dpc_ws
source /opt/ros/noetic/setup.bash
```

Initialize rosdep once if it has not already been initialized:

```bash
sudo rosdep init
```

Update the Noetic dependency index and install the package dependencies:

```bash
rosdep update --rosdistro noetic --include-eol-distros
rosdep install --from-paths src --ignore-src --rosdistro noetic -r -y
```

Build and source the workspace:

```bash
catkin config --extend /opt/ros/noetic
catkin build -j8 -p1 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
```

Use fewer build jobs if memory is limited. Source `~/lio_dpc_ws/devel/setup.bash` in each new terminal before running the nodes.

### g2o

g2o is fetched automatically through CMake FetchContent. The build pins the official `20200410_git` commit, `6759465171a21087b47c246b611ab0aa19bd3be6`, and verifies the downloaded archive with SHA256. Only `core`, `stuff`, and `solver_cholmod` are built.

The first configuration requires access to GitHub. Downloaded sources and build files are cached under `build/lio_dpc/_deps`; subsequent builds reuse that cache. No separate g2o installation or Git submodule initialization is required.

For an offline build, obtain and extract the [same g2o revision](https://github.com/RainerKuemmerle/g2o/tree/6759465171a21087b47c246b611ab0aa19bd3be6), then supply its source directory:

```bash
catkin build -j8 -p1 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DFETCHCONTENT_SOURCE_DIR_G2O=/path/to/extracted/g2o
```

Other dependencies are located through `find_package`. Custom installations can be selected with `CMAKE_PREFIX_PATH` or the corresponding `<Package>_DIR`, without editing project source files.

## Quick Start

Use a ROS bag from an open dataset such as **UTBM** or **NCLT**. The pipeline subscribes to LiDAR and IMU topics and requires no dataset-specific directory layout or loader.

Inspect the available topics:

```bash
rosbag info /path/to/utbm.bag
```

Use a sensor configuration matching the recording, with [ouster64.yaml](config/ouster64.yaml) as a reference. Set the input topics to those in your bag:

```yaml
common:
  lid_topic: /your_lidar_topic
  imu_topic: /your_imu_topic
```

The LiDAR type, scan timing, and LiDAR–IMU extrinsics should match the sensors used in the recording. The included YAML is an Ouster-64 example.

Start LIO-DPC in the first terminal:

```bash
source ~/lio_dpc_ws/devel/setup.bash
roslaunch lio_dpc lio_mapping.launch \
  config:=/path/to/lio.yaml \
  use_sim_time:=true \
  dataset:=utbm
```

Play the bag in a second terminal:

```bash
source ~/lio_dpc_ws/devel/setup.bash
rosbag play --clock /path/to/utbm.bag
```

The same commands apply to NCLT and other ROS bags: use the corresponding bag path, sensor configuration, and input topics. `dataset` only names the output directory; it does not select a dataset reader or input format. Press `Ctrl+C` in the LIO-DPC terminal after playback to save the trajectories and shut down.

Useful launch arguments:

| Argument | Default | Description |
| --- | --- | --- |
| `config` | `<lio_dpc>/config/ouster64.yaml` | Sensor and algorithm configuration |
| `use_sim_time` | `false` | Set to `true` when playing bags with `--clock` |
| `nearest_neighbor_type` | `1` | `1`: ikd-Tree; `2`: iVox |
| `loop_closure` | `true` | Enable loop detection and optimization |
| `save_path` | `true` | Save trajectories and timing records at shutdown |
| `dataset` | `ouster` | Output subdirectory name |
| `log_dir` | `<lio_dpc package>/log` | Output root directory |

## Trajectory Output and Evaluation

With `save_path:=true` and `dataset:=utbm`, a normal shutdown writes:

```text
<lio_dpc package>/log/utbm/
├── ori_path.txt          # Frontend poses at processed-frame timestamps
├── opt_path.txt          # Optimized keyframe poses
└── run_time_log.csv      # timestamp,stage,time_ms
```

Set `log_dir` and `dataset` to change the output location. Running again with the same output directory replaces those files.

Both trajectory files use the TUM format:

```text
timestamp tx ty tz qx qy qz qw
```

If a synchronized ground-truth trajectory is available in TUM format, absolute pose error can be evaluated with [evo](https://github.com/MichaelGrupp/evo/wiki/Metrics):

```bash
trajectory_dir="$(rospack find lio_dpc)/log/utbm"

evo_ape tum /path/to/ground_truth.txt "$trajectory_dir/ori_path.txt" --align --plot
evo_ape tum /path/to/ground_truth.txt "$trajectory_dir/opt_path.txt" --align --plot
```

`ori_path.txt` contains processed-frame poses, whereas `opt_path.txt` contains keyframes. Use the same evaluation timestamps and alignment policy when comparing their errors. Use the corresponding ground truth for the recording; refer to the paper for its benchmark settings and results.

## Citation

If you use LIO-DPC in your research, please cite:

```bibtex
@inproceedings{mu2025liodpc,
  title     = {{LIO-DPC}: Accurate and Fast {LiDAR-Inertial} Odometry with Dynamic Pose Chain},
  author    = {Mu, Yuexin and Ren, Ao and Liu, Duo and Zhang, Zihao and Lu, Haojie and Zhou, Longyi and Tan, Huachen and Zhong, Kan and Tan, Yujuan and Qin, Chaoxia},
  booktitle = {2025 62nd ACM/IEEE Design Automation Conference (DAC)},
  year      = {2025},
  doi       = {10.1109/DAC63849.2025.11345708}
}
```

## Acknowledgements

We acknowledge [FAST-LIO](https://github.com/hku-mars/FAST_LIO), [Faster-LIO](https://github.com/gaoxiang12/faster-lio), [IKFoM](https://github.com/hku-mars/IKFoM), [ikd-Tree](https://github.com/hku-mars/ikd-Tree), [g2o](https://github.com/RainerKuemmerle/g2o), [Sophus](https://github.com/strasdat/Sophus), and [PCL](https://github.com/PointCloudLibrary/pcl).
