# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

SVIn+ (IROS 2026): underwater state estimation that tightly couples stereo vision + IMU + water-pressure depth + DVL
velocity, and loosely couples a 3D-sonar odometry pose (e.g. KISS-ICP on sonar point clouds), on top of OKVIS / SVIn2.
ROS 2 Jazzy (Ubuntu 24.04; README says Humble should also work). Packages (colcon workspace `src/`):

- `okvis_ros/` - ROS 2 wrapper + vendored OKVIS (`okvis_ros/okvis/`, plain CMake, added via `add_subdirectory`).
  Node `okvis_node` (`src/okvis_node.cpp`), helpers `stereo_sync` (decompress + sync stereo) and `uncompress_image`.
- `pose_graph/` - loop closure / pose-graph node (`pose_graph_node`), DBoW2 (`ThirdParty/`), BRIEF vocabulary (`Vocabulary/`, 58 MB).
- `depth_node_py/`, `waterlinked_a50_ros_driver/` - message-only packages (Depth.msg, DVL msgs); okvis depends on them.
- `config/*.yaml` - rig configs (installed to `share/okvis_ros/config`), `okvis_ros/launch/*.launch.py` - launch files.
- `colmap_groundtruth/` - COLMAP trajectories of the AFRL underwater dataset (SVIn2 era).

## Architecture (estimator)

- `okvis_ros/src/Subscriber.cpp`: topics (relative names, remapped in launch files): `camera0`, `camera1` (Image),
  `imu`, `depth` (nav_msgs/Odometry, uses `pose.position.z` = depth below surface, positive down),
  `dvl_vel` (Odometry, `twist.linear` = velocity in DVL frame, `twist.covariance[0,7,14]` = variances),
  `sonar3dOdom` (Odometry pose + 6x6 covariance). Subscribed only if `isDepthUsed` / `isDVLUsed` / `is3DSonarOdomUsed`.
- `okvis/okvis_multisensor_processing/src/ThreadedKFVio.cpp` + `*FrameSynchronizer.cpp`: associates depth/DVL/sonar
  samples to frames; `okvis/okvis_ceres/src/Estimator.cpp::addStates` adds the factors:
  `DepthError` (z_W = first_depth - depth*depth_scaling, no lever arm), `DvlError`
  (v_V = R_VS (R_WS^T v_W + omega x p_SV), lever arm with interpolated gyro), sonar relative-pose error.
- Config keys: `isDepthUsed`, `depth_params`, `isDVLUsed`, `dvl_params` (T_SV, noise_multiplier, time_threshold,
  robust loss, constrain_z_velocity), `is3DSonarOdomUsed`, `3dS_params`. `displayImages: true` opens OpenCV windows
  (set false for headless).
- Output: `/okvis_odometry` (Odometry), `/okvis_path`, keyframe topics for pose_graph.
- CMake adds `-march=native`: binaries are host-specific.
- Build fetches opengv (GitHub) and, unless `-DUSE_SYSTEM_BRISK=ON`, BRISK 2.0.8 via ExternalProject; Ceres >= 2.1
  from the system. `pose_graph` needs BRISK installed system-wide (`find_package(brisk 2)`).

## Commands

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_SYSTEM_BRISK=ON
source install/setup.bash
ros2 launch okvis_ros svin_aqua2_A6_uw.launch.py   # IROS 2026 Aqua2 A6 dataset (not public) + RViz
```

Config/launch changes require a rebuild (they are installed into `install/`).

## Docker (replication)

- `Dockerfile` (ROS 2 Jazzy ros-base, BRISK 2.0.8, colcon build of all four packages, CPU only).
- `docker/run_demo.sh` (default CMD): generates a synthetic underwater sequence (`docker/make_synthetic_bag.py`:
  down-looking stereo 640x480@20 Hz over a textured seafloor, IMU 200 Hz, depth 20 Hz, DVL 10 Hz, with a 3 s
  "turbid water" low-texture segment), plays it twice into `okvis_node` (config `docker/config_synthetic.yaml`):
  SVIn+ (VI + depth + DVL) and VIO-only, and evaluates ATE with `docker/record_and_eval.py`.
  Prints `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t osrr/cmburgul__svin-plus:demo .
docker run --rm --name osrr_svinplus -e ROS_DOMAIN_ID=207 osrr/cmburgul__svin-plus:demo
```
