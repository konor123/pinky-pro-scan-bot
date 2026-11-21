#!/usr/bin/env bash
# 로봇에서 돌고 있는 slam_toolbox의 /map을 ~/maps/<name>.pgm·.yaml로 저장한다.
# robot_scan 위에 mapping을 얹었으면 그 도메인(로봇 안에서만 통신)으로, 아니면 기본 도메인으로 저장한다.
set -euo pipefail

NAME="${1:?usage: save_map.sh <map name> [host]}"
HOST="${2:-pinky}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

DOMAIN_ID="$("$ROOT/scripts/robot.sh" -H "$HOST" domain)"
PRE_ENV=""
if [ -n "$DOMAIN_ID" ]; then
    PRE_ENV="export ROS_DOMAIN_ID=$DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && "
fi

ssh "$HOST" "source /opt/ros/jazzy/setup.bash && ${PRE_ENV}mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/$NAME"
