---
venue: IROS
year: 2026
repo: cmburgul__SVIn-Plus
url: https://github.com/cmburgul/SVIn-Plus
commit: 463da80
paper: "SVIn+: Multi-Modal Framework for Robust Underwater State Estimation using 3D Sonar, Visual-Inertial, Water-Pressure, and DVL"
languages: C++, Python (minor)
ros: ROS 2 Jazzy
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/make_synthetic_bag.py, docker/record_and_eval.py, docker/config_synthetic.yaml
base_image: ros:jazzy-ros-base (Ubuntu 24.04)
gpu_required: "no"
data: "synthetic (generated at run time: 40 s stereo+IMU+depth+DVL ROS 2 bag, ~475 MB in /tmp of the container)"
demo: okvis_node (SVIn+ estimator) on a synthetic underwater figure-eight over a textured seafloor, run with VI+depth+DVL and VI-only, ATE vs ground truth
run_command: docker build --progress=plain -t osrr/cmburgul__svin-plus:demo . && docker run --rm --name osrr_svinplus -e ROS_DOMAIN_ID=207 osrr/cmburgul__svin-plus:demo
result: partial
result_detail: "synthetic 40 s / 35.7 m sequence: SVIn+ (VI+depth+DVL) ATE 0.011 m, 796/801 frames, 781 depth + 391 DVL factors; VIO-only ATE 0.042 m; paper's Aqua2 dataset not public, sonar path untested"
fixes: brisk_DIR=/usr/local/lib/CMake/brisk (BRISK installs config under capital-C CMake/); USE_SYSTEM_BRISK=ON; displayImages false for headless; rosbag2_py TopicMetadata Jazzy positional signature; launch okvis_node binary directly (ros2 run wrapper left orphan node)
image_size: 3.92 GB
build_minutes: 12
work_minutes: 55
date: "2026-12-06"
---

## Summary

SVIn+ (OKVIS/SVIn2-based, ROS 2 Jazzy) builds cleanly in a CPU-only Docker image following `install.md`
(one CMake path fix for BRISK). The IROS 2026 Aqua2 A6 dataset used by the provided launch file
(`svin_aqua2_A6_uw.launch.py`) is not published (README "Running the project: ToDo", no link anywhere), so the demo
uses a synthetic underwater sequence generated inside the container: down-looking stereo over a textured seafloor,
200 Hz IMU, pressure depth and DVL velocity, published under the topic names/message types that
`okvis_ros/src/Subscriber.cpp` expects (`nav_msgs/Odometry` for depth and DVL). The real `okvis_node` fuses them
(the log shows the `DepthError` and `DvlError` factors being added), and the estimate is compared with ground truth:
ATE 1.1 cm over 35.7 m with depth+DVL vs 4.2 cm visual-inertial only. Marked `partial` because the paper's data and
the 3D-sonar (KISS-ICP odometry) input could not be exercised, and the numbers on synthetic data are not paper results.

## Repository

- `okvis_ros/` (OKVIS fork + ROS 2 node `okvis_node`, `stereo_sync`), `pose_graph/` (DBoW2 loop closure),
  `depth_node_py/`, `waterlinked_a50_ros_driver/` (message packages), `config/` (rig YAMLs), `colmap_groundtruth/`
  (AFRL dataset COLMAP trajectories from SVIn2).
- README at HEAD contains an unresolved merge marker (`<<<<<<< HEAD` / `=======`, no `>>>>>>>`): the HEAD side is just
  the title; the other side has the description, prerequisites (Ubuntu 24.04 + Jazzy), points to `install.md`, and
  `ros2 launch okvis_ros svin_aqua2_A6_uw.launch.py` for "IROS 2026 Dataset". No dataset URL.
- New sensors: depth (`isDepthUsed`, `DepthError`: z_W = first_depth - depth), DVL (`isDVLUsed`, `DvlError` on
  body velocity with lever arm), 3D-sonar odometry (`is3DSonarOdomUsed`, relative-pose factor).
- CMake: `-march=native`; fetches opengv from GitHub and (by default) BRISK 2.0.8 via ExternalProject; Ceres from system.

## Steps

1. Read README (both sides of the conflict), `install.md`, CMakeLists, `Subscriber.cpp`, `Estimator.cpp`,
   `DepthError.cpp`, `DvlError.cpp`, launch files and config. No Docker files upstream; no deep learning.
2. Dockerfile: `ros:jazzy-ros-base` + apt deps from install.md (PCL, glog, gflags, BLAS/LAPACK, SuiteSparse, OpenCV,
   Ceres 2.2, pcl_ros, tf2_sensor_msgs, image-transport plugins, rosbag2_py), BRISK 2.0.8 from the Imperial URL (still
   live), colcon build with MAKEFLAGS=-j3, one package at a time. Only upstream source dirs are COPY'd so that edits to
   `docker/` do not invalidate the build layer.
3. Build 1 failed (masked by `| tail`, fixed with `pipefail`):
   `CMake Error at okvis/CMakeLists.txt:87 (find_package): Could not find ... "brisk" (requested version 2)`.
   BRISK installs `briskConfig.cmake` to `/usr/local/lib/CMake/brisk` (capital C), not searched by CMake. Fix:
   `-DUSE_SYSTEM_BRISK=ON -Dbrisk_DIR=/usr/local/lib/CMake/brisk` (pose_graph needs the system BRISK anyway).
   Build 2: all 4 packages built (colcon 367 s; apt layer 314 s; host load ~9-11).
4. Data: wrote `docker/make_synthetic_bag.py` (figure-eight 8 m x 4 m at ~3 m altitude with roll/pitch/yaw
   oscillations, smooth start from rest; 640x480 mono8 stereo, 12 cm baseline, 20 Hz; IMU 200 Hz specific force +
   noise; depth = surface - z at 20 Hz; DVL velocity in a DVL frame offset by (-0.2, 0, -0.1) m at 10 Hz incl. lever
   arm; a 3 s "turbid water" hazy/blurred segment at 20-23 s). `docker/config_synthetic.yaml` is the A6 config with the
   rig geometry replaced, `displayImages: false`, `isDepthUsed/isDVLUsed: true`, `depth_scaling: 1.0`.
5. First run: `rosbag2_py.TopicMetadata(name=..., ...)` keyword ctor rejected on Jazzy -> positional `(id, name, type, fmt)`;
   `set -u` broke `setup.bash` (AMENT_TRACE_SETUP_FILES) -> removed.
6. Run 1: SVIn+ ATE 0.010 m; VIO-only only 194/801 poses and a `IMU measurement from the past` exception in the SVIn+
   log. Cause: `ros2 run` wrapper PID was killed, leaving the first `okvis_node` alive into the second run. Fixed by
   starting the binary directly and `pkill` after each run. Runs 2 and 3 clean.

## Result

Run 3 (host load average 8.5 -> 7.3, `uptime`; wall 198 s for the whole demo, bag played at 0.5x):

```
[demo] ROS_DOMAIN_ID=207 duration=40s turbid=20:23 rate=0.5
[gen] wrote 801 stereo frames, 8001 IMU samples, duration 40.0 s, turbid=20:23 -> /out/run3
[demo] [svin_plus] bag played in 84 s
[demo] [svin_plus] okvis_node: 781 depth factors logged, 391 DVL factors logged
[eval] svin_plus ATE_RMSE=0.011 m max=0.137 m final=0.006 m z_RMSE=0.002 m path=35.7 m (0.03% of path) matched=796/801
[demo] [vio_only] bag played in 83 s
[demo] [vio_only] okvis_node: 0 depth factors logged, 0 DVL factors logged
[eval] vio_only ATE_RMSE=0.042 m max=0.107 m final=0.036 m z_RMSE=0.004 m path=35.7 m (0.12% of path) matched=800/801
[demo] SVIn+ (VI+depth+DVL) ATE_RMSE=0.011 m, matched frames=796/801
[demo] RESULT: PASS
```

Run 2 gave the same picture (SVIn+ 0.011 m, VIO-only 0.034 m, z RMSE 0.002 vs 0.022 m).
ATE is after SE(3) alignment (no scale) of `/okvis_odometry` positions to ground truth at image timestamps.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/cmburgul__SVIn-Plus.git
cd cmburgul__SVIn-Plus
docker build --progress=plain -t osrr/cmburgul__svin-plus:demo .
docker run --rm --name osrr_svinplus -e ROS_DOMAIN_ID=207 osrr/cmburgul__svin-plus:demo
# options: -e DURATION=40 -e TURBID=20:23 -e RATE=0.5 -e ATE_MAX=0.30 ; keep outputs: -e OUT=/out/x -v $PWD/out:/out
```

Build log and run outputs (trajectories, okvis logs): `/data/ecervera/replication_scratch/cmburgul__SVIn-Plus/`.

## Limitations / notes

- The paper's IROS 2026 Aqua2 A6 dataset (compressed stereo, `/a6/dvl/velocity`, `/a6/depth_stamped`, `/kiss/odometry`)
  is not public; the paper's results could not be reproduced. The synthetic data is ideal (pinhole, no distortion,
  planar scene, low noise), so absolute errors are far below any real underwater run.
- 3D-sonar odometry fusion (`is3DSonarOdomUsed`) and `pose_graph_node` (loop closure) were built but not run; the
  sonar odometry in the paper comes from an external KISS-ICP pipeline not in this repo.
- The provided launch files also start RViz and `stereo_sync` (compressed images); the demo launches `okvis_node`
  directly with remaps instead. In the shipped config `displayImages: true` opens OpenCV windows (needs a display).
- `-march=native` makes the image host-specific (rebuild on another CPU).
- CPU only (GPU on the host was down); no GPU is needed by this code.
- install.md BRISK URL and opengv GitHub fetch still work (2026-12-06).
