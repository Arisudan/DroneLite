#!/usr/bin/env bash
# Light Gazebo simulation for the FC velocity mode / scripted moves (2026-12-01): Gazebo headless + the simulated FC (firmware v4.9 laws) + the simulated radio. NO camera, depth model, VO or map.
# SIMULATION ONLY (no hardware). Use with tools_scripts/sim_move_test.py.      ./run_light_sim.sh start | stop | status
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; cd "$HERE"; ST="$HOME/.local/state/droneforge/light_sim"; mkdir -p "$ST"
PAT='^\S*(gz sim -s|python3 \S*controllers/(fc_v4_5_bridge|sim_radio)\.py|\S*parameter_bridge|\S*image_bridge)'
running() { pgrep -f -- "$PAT" 2>/dev/null | sort -u; }
case "${1:-}" in
  start)
    [ -n "$(running)" ] && { echo "already running (./run_light_sim.sh stop first)"; exit 1; }
    set +u; source /opt/ros/jazzy/setup.bash; set -u
    export FASTRTPS_DEFAULT_PROFILES_FILE="$HERE/config/fastdds_shm.xml" GZ_SIM_RESOURCE_PATH="$HERE/models:$HERE/third_party/small_house_src/models:${GZ_SIM_RESOURCE_PATH:-}" DF_FW="${DF_FW:-v49}"
    [ -f worlds/droneforge_house.sdf ] || python3 tools/make_house_world.py --camera 640x480@15
    setsid gz sim -s -r --headless-rendering worlds/droneforge_house.sdf > "$ST/gz.log" 2>&1 < /dev/null &
    sleep 20
    setsid ros2 run ros_gz_bridge parameter_bridge /droneforge/command/motor_speed@actuator_msgs/msg/Actuators]gz.msgs.Actuators /droneforge/sensors/imu@sensor_msgs/msg/Imu[gz.msgs.IMU \
      /droneforge/sensors/rangefinder@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /droneforge/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > "$ST/bridge.log" 2>&1 < /dev/null &
    sleep 3
    setsid python3 controllers/fc_v4_5_bridge.py > "$ST/fc_bridge.log" 2>&1 < /dev/null &
    setsid python3 controllers/sim_radio.py > "$ST/sim_radio.log" 2>&1 < /dev/null &
    sleep 4; echo "light simulation started (DF_FW=$DF_FW), logs $ST; radio: $HOME/.config/droneforge/sim_radio"; grep -h "FC firmware hold laws" "$ST/fc_bridge.log" | tail -1;;
  stop) P=$(running); [ -n "$P" ] && kill $P 2>/dev/null; sleep 2; P=$(running); [ -n "$P" ] && kill -9 $P 2>/dev/null; echo "light simulation stopped";;
  status) echo "processes: $(running | wc -l)";;
  *) echo "usage: ./run_light_sim.sh start | stop | status"; exit 2;;
esac
