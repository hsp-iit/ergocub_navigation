#!/bin/bash
# Wraps `ros2 launch` so that it can be stopped from yarpmanager.
#
# yarpmanager's Stop makes yarprun send SIGTERM to the process it started, but `ros2 launch`
# shuts its nodes down only on SIGINT (Ctrl-C): on SIGTERM it exits at once and leaves the
# nodes running (https://github.com/ros2/launch/issues/666). This script turns SIGTERM into a
# SIGINT to the whole launch process group (launch and its nodes), then waits for launch to
# exit, so yarpmanager reports "stopped" only once the nodes are really gone. Launch sends
# SIGTERM to nodes still running 5 s after the SIGINT and SIGKILL 5 s later, within the 15 s
# yarpmanager waits after Stop.
#
# yarpmanager's Kill sends SIGKILL to this script, which cannot be trapped: after a Kill the
# nodes are left running.
#
# Usage, in a yarpmanager module (the arguments are the ones of `ros2 launch`):
#   <name>/path/to/ros2_launch.sh</name>
#   <parameters>ergocub_navigation launch_all.launch.py [args...]</parameters>

if [ "$#" -lt 1 ]; then
    echo "Usage: $0 [package] <launch_file> [args...]" >&2
    exit 2
fi

# Job control gives the launch its own process group (its PGID is its PID) and starts it with
# SIGINT not ignored: without it, bash ignores SIGINT in background commands and launch would
# never see the SIGINT.
set -m

ros2 launch "$@" --noninteractive &
launch_pid=$!
echo "ros2 launch started, process group $launch_pid"

_term() {
    echo "Stopping ros2 launch: sending SIGINT to process group $launch_pid"
    kill -INT -- "-$launch_pid" 2>/dev/null
}
trap _term TERM INT

# A trapped signal makes `wait` return early: keep waiting until launch has really exited
status=0
while kill -0 "$launch_pid" 2>/dev/null; do
    wait "$launch_pid"
    status=$?
done
exit "$status"
