# Robot image

Docker image to run the ergoCub navigation stack **on the real robot** (or on a laptop
connected to it). For the Gazebo simulation image see [`../sim`](../sim/README.md).

Image: `hsp/ergocub_nav_base:ergocubSN001_jazzy`, built from `Dockerfile_jazzy` on
Ubuntu 24.04. It contains:

- ROS 2 Jazzy (`desktop`), Nav2, slam-toolbox, perception, CycloneDDS
  (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`);
- robotology-superbuild pinned to the **same version as the robot** (YARP 4.0.2, see
  [Superbuild version](#superbuild-version)), without Gazebo and dynamics;
- `yarp-devices-ros2` and `ergocub-software`;
- a ROS 2 workspace in `~/ros2_workspace` with `bt_nav2_ergocub`, `pointcloud_to_laserscan`,
  `theta_star_oriented` and `ergocub_navigation`;
- VS Code, and a non-root user `ecub_docker` with passwordless `sudo`.

> **Supported robots:** only **ergoCubSN001** is currently supported. The SN000 and SN002
> entries in `run.sh` and their files in `config/` are kept for future use, but no image is
> built for them.

## Prerequisites

- Docker ([installation guide](https://docs.docker.com/engine/install/ubuntu/)).
- A running X server on the host: the run scripts call `xhost +` so the container can open
  GUIs such as RViz.
- On the robot, `YARP_ROBOT_NAME` must be set:

  ```bash
  export YARP_ROBOT_NAME=ergoCubSN001
  ```

## Networking configuration

The container talks to the robot over YARP and ROS 2 (CycloneDDS). Two files, mounted at run
time, control this:

- **`config/yarp_<robot>.conf`** → `~/.config/yarp/yarp.conf`: one line `IP PORT` with the
  address of the machine running `yarpserver`, e.g. `10.0.2.14 10000`.
- **`config/cyclonedds_<robot>.xml`** → `~/cyclonedds.xml` (`CYCLONEDDS_URI`): the network
  interface to bind to and the peer addresses for ROS 2 discovery (multicast is disabled).

`config/yarp.conf` and `config/cyclonedds.xml` are the generic versions used by
`run_laptop.sh` when `YARP_ROBOT_NAME` is not a known robot.

**Check the IP addresses in these files before running.**

## Build

```bash
./build_docker.sh
```

The script can be launched from any directory: the build context is this folder
(`docker/robot`). It takes no arguments, because no git identity is baked into the image
(see [Git identity](#git-identity)).

`ergocub_navigation` is **cloned from GitHub** (branch `main` of `hsp-iit/ergocub_navigation`)
in the last layer of the image, so the image contains what has been pushed, not your local
checkout. That layer is rebuilt automatically when the branch head moves. To build another
branch, from the repository root:

```bash
docker build docker/robot -f docker/robot/Dockerfile_jazzy \
    --build-arg ERGOCUB_NAV_BRANCH=<branch> -t hsp/ergocub_nav_base:ergocubSN001_jazzy
```

### Superbuild version

The robotology-superbuild in the image must match the one on the robot. It is set by build
args in `Dockerfile_jazzy`:

| Build arg | Current value | Meaning |
|---|---|---|
| `SUPERBUILD_COMMIT` | `c8219e7` (`yarp4Migration` branch) | superbuild commit, fetched by hash |
| `SUPERBUILD_TAGS` | `Unstable` | tags profile: YARP `yarp-4.0` and the `YARP4` branches of the dependent projects |
| `YARP_DEVICES_ROS2_REF` | `YARP4` | must follow `yarp-devices-ros2_TAG` of the profile above |

When the robot superbuild is updated, update these values too.

### SWIG issue on Ubuntu 24.04

YARP's Python bindings can fail to build with the apt SWIG 4.2.0
([robotology/yarp#3083](https://github.com/robotology/yarp/issues/3083)). If this happens,
run [`fix_swig_yarp.sh`](fix_swig_yarp.sh) inside the container: it replaces SWIG with
YARP's prebuilt 4.3.0 and reconfigures the YARP build in
`~/robotology-superbuild/build/src/YARP` (override with `YARP_BUILD_DIR=...`).

## Run

### On the robot

```bash
./run.sh
```

`run.sh` exits if `YARP_ROBOT_NAME` is unset or unknown. Otherwise it starts the container
with `--rm --network=host --privileged`, the host X display and `/dev/dri/card0`, and mounts:

- the robot's `yarp.conf` and `cyclonedds.xml` (see [Networking](#networking-configuration));
- the host `~/.gitconfig`, read-only (see [Git identity](#git-identity));
- the host rosbags folder `/media/ergocub/OS/rosbags` → `~/rosbags` (edit the path in
  `run.sh` for another machine).

At startup, the container opens a **terminator window running
`yarprun --server /nav-container --log`**, so `yarpmanager` can start modules inside the
container (use `/nav-container` as the node name in its applications; see
[yarpmanager applications](../../README.md#yarpmanager-applications)). The window uses an
interactive shell, so the superbuild and ROS setup from `.bashrc` is sourced; if `yarprun`
stops, the window falls back to a shell where it can be restarted. The terminal that
launched `run.sh` gets a plain `bash` as before: exiting it stops the container, terminator
included. Terminator's own output goes to `/tmp/terminator.log` inside the container. To
change the server name, edit `YARPRUN_NAME` in `run.sh`.

The container is removed on exit (`--rm`): anything not saved in a mounted folder, or
pushed, is lost.

### On a laptop

```bash
./run_laptop.sh
```

Same as `run.sh`, without the rosbags mount and without the `yarprun` terminator window. It uses the robot's config files if
`YARP_ROBOT_NAME` is a known robot, and the generic `config/yarp.conf` and
`config/cyclonedds.xml` otherwise. `YARP_ROBOT_NAME` is forwarded to the container only if
it is set.

### Git identity

Both run scripts mount the host user's `~/.gitconfig` read-only, so commits made inside the
container use the identity of whoever launched it (on the robot, the robot account's
config). If the file does not exist, nothing is mounted and git has no identity in the
container. Because the mount is read-only, set the identity on the host
(`git config --global user.name/user.email`), not inside the container.

## Files

| File | Purpose |
|---|---|
| `Dockerfile_jazzy` | image definition |
| `build_docker.sh` | builds `hsp/ergocub_nav_base:ergocubSN001_jazzy` |
| `run.sh` | runs the image on the robot |
| `run_laptop.sh` | runs the image on a laptop |
| `config/` | per-robot and generic YARP / CycloneDDS configs |
| `fix_swig_yarp.sh` | workaround for the SWIG 4.2.0 bug |
| `xorg.conf` | dummy Xorg config copied into the image, for a headless virtual X server (VNC / remote GUI) |
| `maps/` | example navigation map (`empty_map_wide.png`) |
