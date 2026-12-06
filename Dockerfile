# SVIn+ (IROS 2026) -- replication image, ROS 2 Jazzy / Ubuntu 24.04, CPU only.
#
# Build:
#   docker build --progress=plain -t osrr/cmburgul__svin-plus:demo .
# Demo (headless, self-terminating; synthetic underwater stereo+IMU+pressure+DVL bag,
# runs okvis_node with DVL + depth fusion, compares the estimate to ground truth):
#   docker run --rm --name osrr_svinplus -e ROS_DOMAIN_ID=207 osrr/cmburgul__svin-plus:demo
# Prints "[demo] RESULT: PASS|FAIL" at the end.
# Interactive:
#   docker run --rm -it --name osrr_svinplus -e ROS_DOMAIN_ID=207 osrr/cmburgul__svin-plus:demo bash
FROM ros:jazzy-ros-base

ARG MAKEFLAGS=-j3
ENV MAKEFLAGS=${MAKEFLAGS} DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      wget unzip git cmake build-essential \
      libpcl-dev libgoogle-glog-dev libgflags-dev libblas-dev liblapack-dev libatlas-base-dev \
      libeigen3-dev libsuitesparse-dev libopencv-dev libceres-dev libboost-all-dev \
      ros-jazzy-pcl-ros ros-jazzy-tf2-sensor-msgs ros-jazzy-tf2-geometry-msgs ros-jazzy-cv-bridge \
      ros-jazzy-image-transport ros-jazzy-compressed-image-transport ros-jazzy-image-transport-plugins \
      ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-default-plugins \
      python3-numpy python3-opencv python3-scipy \
    && rm -rf /var/lib/apt/lists/*

# BRISK 2.0.8 (install.md); okvis + pose_graph find it via find_package(brisk 2)
RUN cd /tmp && wget -q https://www.doc.ic.ac.uk/~sleutene/software/brisk-2.0.8.zip \
    && unzip -q brisk-2.0.8.zip && cd brisk && mkdir build && cd build \
    && cmake -DCMAKE_BUILD_TYPE=Release .. && make ${MAKEFLAGS} && make install \
    && cd / && rm -rf /tmp/brisk*

WORKDIR /ws
SHELL ["/bin/bash", "-c"]
# copy only the upstream sources, so that editing docker/ does not invalidate the build layer
COPY okvis_ros /ws/src/SVIn-Plus/okvis_ros
COPY pose_graph /ws/src/SVIn-Plus/pose_graph
COPY depth_node_py /ws/src/SVIn-Plus/depth_node_py
COPY waterlinked_a50_ros_driver /ws/src/SVIn-Plus/waterlinked_a50_ros_driver
COPY config /ws/src/SVIn-Plus/config
COPY rviz_config /ws/src/SVIn-Plus/rviz_config
# brisk installs its config to /usr/local/lib/CMake/brisk (capital C), not on CMake's search path
RUN set -o pipefail; . /opt/ros/jazzy/setup.sh && colcon build --parallel-workers 1 \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_SYSTEM_BRISK=ON -Dbrisk_DIR=/usr/local/lib/CMake/brisk \
      --event-handlers console_direct+ 2>&1 | tail -n 200

COPY docker /ws/docker
RUN chmod +x /ws/docker/*.sh
CMD ["/ws/docker/run_demo.sh"]
