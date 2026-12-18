#!/bin/bash
NAME=hsp/ergocub_nav_base

# Config paths are relative to this folder (docker/robot), so it can be launched from any directory
cd "$(dirname "$0")"

sudo xhost +

if [ -z "$YARP_ROBOT_NAME" ]; then
    echo "YARP_ROBOT_NAME is not set or is empty. Please export it, e.g. export YARP_ROBOT_NAME=ergoCubSN001"
    exit 1
else
    echo "Launching docker for robot: $YARP_ROBOT_NAME"
fi

CYCLONE_PATH=""
YARP_CONF_PATH=""

if [ "$YARP_ROBOT_NAME" == "ergoCubSN000" ]; then
    CYCLONE_PATH=./config/cyclonedds_ergoCubSN000.xml
    YARP_CONF_PATH=./config/yarp_ergoCubSN000.conf
    TAG=ergocubSN000
elif [ "$YARP_ROBOT_NAME" == "ergoCubSN001" ]; then
    CYCLONE_PATH=./config/cyclonedds_ergoCubSN001.xml
    YARP_CONF_PATH=./config/yarp_ergoCubSN001.conf
    TAG=ergocubSN001_jazzy
elif [ "$YARP_ROBOT_NAME" == "ergoCubSN002" ]; then
    CYCLONE_PATH=./config/cyclonedds_ergoCubSN002.xml
    YARP_CONF_PATH=./config/yarp_ergoCubSN002.conf
    TAG=ergocubSN002
else
     echo "Unknown robot name: $YARP_ROBOT_NAME exiting..."
     exit 1
fi

CONTAINER_NAME="ecub_docker"
IMAGE_NAME=${NAME}:${TAG}
CONTAINER_USER="ecub_docker"

echo "Running container with image: ${IMAGE_NAME}"

# Git identity comes from the host user's config, mounted read-only. It is only mounted
# if it exists: a missing source path would make docker create a root-owned directory there.
GIT_CONFIG_MOUNT=()
if [ -f "$HOME/.gitconfig" ]; then
    GIT_CONFIG_MOUNT=(-v "$HOME/.gitconfig:/home/ecub_docker/.gitconfig:ro")
else
    echo "Warning: $HOME/.gitconfig not found, git inside the container has no user identity"
fi

# At startup the container opens a terminator window running a yarprun server, so yarpmanager
# can start modules in this container. It uses `bash -i` so that .bashrc (superbuild and ROS
# setup) is sourced; if yarprun stops (e.g. no yarpserver reachable) the window falls back to a
# shell. The terminal that launched this script gets a plain bash, as before: exiting it stops
# the container, terminator included. Terminator's own output goes to /tmp/terminator.log.
YARPRUN_NAME=/nav-container
STARTUP_CMD="terminator -x bash -ic 'yarprun --server ${YARPRUN_NAME} --log; exec bash' > /tmp/terminator.log 2>&1 & exec bash"

# create container
sudo docker run --rm\
     --network=host \
     --privileged \
     -it \
     -e DISPLAY=unix${DISPLAY} \
     --device /dev/dri/card0:/dev/dri/card0 \
     -v /tmp/.X11-unix:/tmp/.X11-unix \
     -v $YARP_CONF_PATH:/home/ecub_docker/.config/yarp/yarp.conf \
     -v $CYCLONE_PATH:/home/ecub_docker/cyclonedds.xml \
     "${GIT_CONFIG_MOUNT[@]}" \
     -e YARP_ROBOT_NAME=${YARP_ROBOT_NAME} \
     -v /media/ergocub/OS/rosbags:/home/ecub_docker/rosbags \
     ${IMAGE_NAME} \
     bash -c "$STARTUP_CMD"
