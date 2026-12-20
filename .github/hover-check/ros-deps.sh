#!/bin/bash
set -eo pipefail
export DEBIAN_FRONTEND=noninteractive
# Use the ROS packages already in desktop-full. Ubuntu Focal provides Ceres and SciPy.
apt-get -o Dir::Etc::sourceparts=- -o Acquire::Retries=3 update -qq
apt-get -o Dir::Etc::sourceparts=- install -y -qq --no-install-recommends build-essential libceres-dev python3-scipy python3-opencv python3-yaml python3-numpy
source /opt/ros/noetic/setup.bash
for p in pcl_ros cv_bridge depth_image_proc tf2_ros; do rospack find "$p"; done
