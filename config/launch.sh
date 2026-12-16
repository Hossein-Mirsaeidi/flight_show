#!/bin/bash
# Launch the Crazyswarm2 server with this repository's drone config.
#
#   config/launch.sh backend:=sim rviz:=True    # simulation, 5-drone config
#   config/launch.sh                            # real hardware (backend defaults to cpp)
#   config/launch.sh sut backend:=sim           # the 8-drone S -> U -> T config
#
# An optional first word picks the config: `sut` for crazyflies_sut.yaml,
# nothing for crazyflies.yaml (the 5-drone config the flight shows use). Every
# other argument is passed straight through to `ros2 launch crazyflie
# launch.py`.
#
# The configs are found next to this script, so it works from any directory
# and any clone. For a machine set up differently from the lab's:
#   CRAZYFLIES_YAML=/path/to/your.yaml   fly with your own config instead
#                                        (takes precedence over `sut`)
#   CRAZYSWARM2_WS=/path/to/workspace    Crazyswarm2 workspace
#                                        (default ~/crazyswarm2_ws)
#   ROS_DISTRO=jazzy                     ROS 2 distribution under /opt/ros
#                                        (default: already-sourced one, else humble)
set -e

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
WS_DIR="${CRAZYSWARM2_WS:-$HOME/crazyswarm2_ws}"
WS_SETUP="$WS_DIR/install/setup.bash"

CONFIG="$HERE/crazyflies.yaml"
if [ "$1" = "sut" ]; then
    CONFIG="$HERE/crazyflies_sut.yaml"
    shift
fi
CONFIG="${CRAZYFLIES_YAML:-$CONFIG}"

if [ ! -f "$ROS_SETUP" ]; then
    echo "error: $ROS_SETUP not found -- set ROS_DISTRO to the ROS 2 install under /opt/ros" >&2
    exit 1
fi
if [ ! -f "$WS_SETUP" ]; then
    echo "error: $WS_SETUP not found -- set CRAZYSWARM2_WS to your built Crazyswarm2 workspace" >&2
    exit 1
fi
if [ ! -f "$CONFIG" ]; then
    echo "error: drone config $CONFIG not found" >&2
    exit 1
fi

source "$ROS_SETUP"
source "$WS_SETUP"
echo "Using drone config $CONFIG"
exec ros2 launch crazyflie launch.py crazyflies_yaml_file:="$CONFIG" "$@"
