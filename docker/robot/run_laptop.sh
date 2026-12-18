#!/bin/bash
NAME=hsp/ergocub_nav_base
TAG=ergocubSN001_jazzy

# Config paths are relative to this folder (docker/robot), so it can be launched from any directory
cd "$(dirname "$0")"

sudo xhost +

# Generic laptop configs, overridden when YARP_ROBOT_NAME is a known robot
YARP_CONF_PATH=./config/yarp.conf
CYCLONE_PATH=./config/cyclonedds.xml

case "$YARP_ROBOT_NAME" in
    ergoCubSN000|ergoCubSN001|ergoCubSN002)
        YARP_CONF_PATH=./config/yarp_${YARP_ROBOT_NAME}.conf
        CYCLONE_PATH=./config/cyclonedds_${YARP_ROBOT_NAME}.xml
        ;;
esac

echo "Using ${YARP_CONF_PATH} and ${CYCLONE_PATH}"

# Git identity comes from the host user's config, mounted read-only. It is only mounted
# if it exists: a missing source path would make docker create a root-owned directory there.
GIT_CONFIG_MOUNT=()
if [ -f "$HOME/.gitconfig" ]; then
    GIT_CONFIG_MOUNT=(-v "$HOME/.gitconfig:/home/ecub_docker/.gitconfig:ro")
else
    echo "Warning: $HOME/.gitconfig not found, git inside the container has no user identity"
fi

# Forward YARP_ROBOT_NAME only if set (the launch files read it for the URDF).
# Expanded here because sudo resets the environment.
sudo docker run \
     --network=host --privileged \
     -it \
     --rm \
     -e DISPLAY=unix${DISPLAY} \
     ${YARP_ROBOT_NAME:+-e YARP_ROBOT_NAME=$YARP_ROBOT_NAME} \
     --device /dev/dri/card0:/dev/dri/card0 \
     -v /tmp/.X11-unix:/tmp/.X11-unix \
     -v $YARP_CONF_PATH:/home/ecub_docker/.config/yarp/yarp.conf \
     -v $CYCLONE_PATH:/home/ecub_docker/cyclonedds.xml \
     "${GIT_CONFIG_MOUNT[@]}" \
     ${NAME}:${TAG} bash
