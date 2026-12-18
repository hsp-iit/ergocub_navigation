#!/bin/bash
# Usage: ./build_docker.sh
# The build context is this folder (docker/robot: the Dockerfile COPYs ./xorg.conf), so it can be launched from any directory.
set -euo pipefail
cd "$(dirname "$0")"
ROS_VER=jazzy
docker build . -t hsp/ergocub_nav_base:ergocubSN001_$ROS_VER -f Dockerfile_$ROS_VER
