#!/usr/bin/env bash
set -euo pipefail

image="${TDK_BRIDGE_IMAGE:-pomelo925/ttennis-humble@sha256:1425283e328a041fdb7b0919083ef8bdc2ab481164705e8d5676fa7a63f46edd}"
docker run --rm --network none --platform linux/amd64 -e LC_ALL=C.UTF-8 --entrypoint bash "$image" -ec '
  export LC_ALL=C.UTF-8
  export ROS_MASTER_URI=http://127.0.0.1:11311
  export ROS_IP=127.0.0.1
  export ROS_LOCALHOST_ONLY=1
  export ROS_DOMAIN_ID=83

  roscore >/tmp/roscore.log 2>&1 &
  for attempt in {1..30}; do
    if rosparam list >/dev/null 2>&1; then break; fi
    sleep 1
  done
  rosparam list >/dev/null

  cat > /tmp/smoke-bridge.yml <<YAML
topics:
  - topic: /tdk_bridge_smoke
    type: std_msgs/msg/String
    queue_size: 10
  - topic: /tdk_bridge_echo
    type: std_msgs/msg/String
    queue_size: 10
YAML
  rosparam load /tmp/smoke-bridge.yml
  rostopic pub -r 5 /tdk_bridge_smoke std_msgs/String "data: tdk-bridge-smoke" >/tmp/publisher.log 2>&1 &

  timeout 40s rostopic echo -n 1 /tdk_bridge_echo >/tmp/response.log 2>&1 &
  receiver=$!

  source /ros2_humble/install/setup.bash
  source /ros2_humble/install/ros1_bridge/share/ros1_bridge/local_setup.bash
  ros2 run ros1_bridge parameter_bridge >/tmp/bridge.log 2>&1 &
  ros2 run demo_nodes_cpp listener --ros-args -r chatter:=/tdk_bridge_smoke >/tmp/listener.log 2>&1 &
  for attempt in {1..25}; do
    if grep -Fq "I heard: [tdk-bridge-smoke]" /tmp/listener.log; then break; fi
    sleep 1
  done
  if ! grep -Fq "I heard: [tdk-bridge-smoke]" /tmp/listener.log; then
    cat /tmp/roscore.log /tmp/publisher.log /tmp/bridge.log /tmp/listener.log >&2
    exit 1
  fi
  echo "PASS: ROS 1 to ROS 2 delivered the isolated test message"

  ros2 run demo_nodes_cpp talker --ros-args -r chatter:=/tdk_bridge_echo >/tmp/talker.log 2>&1 &
  if ! wait "$receiver"; then
    cat /tmp/bridge.log /tmp/talker.log /tmp/response.log >&2
    exit 1
  fi
  grep -F "data: \"Hello World:" /tmp/response.log
  echo "PASS: ROS 2 to ROS 1 delivered the isolated test message"
'
