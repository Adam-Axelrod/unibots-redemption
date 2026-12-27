#!/bin/bash
# The real robot's launch file, without the robot: do the sensors end up where they should,
# and does it refuse the printed chassis while its sensor positions are unknown?
# Run after `colcon build`, from the repo root. The smoke test covers only the simulator.
set -eo pipefail
source /opt/ros/humble/setup.bash
source ws/install/setup.bash
LOG=$(mktemp)

setsid ros2 launch robot_bringup robot.launch.py > "$LOG" 2>&1 &
LAUNCH=$!
trap 'kill -INT -- -$LAUNCH 2>/dev/null || true' EXIT
TF=$(timeout 20 ros2 run tf2_ros tf2_echo base_footprint laser_frame 2>&1 | grep -m1 Translation || true)
echo "base_footprint -> laser_frame: $TF"
if ! grep -q -- '-0.005, 0.000, 0.144' <<< "$TF"; then   # 0.05 + 0.094079 up
    echo "::error::robot.launch.py doesn't put the lidar where it is on Yahboom's car"
    cat "$LOG"
    exit 1
fi

if grep -q "): None" ws/src/robot_bringup/robot_bringup/printed_chassis.py; then
    OUT=$(timeout 20 ros2 launch robot_bringup robot.launch.py chassis:=printed 2>&1 || true)
    if ! grep -q "cad/params.py" <<< "$OUT"; then
        echo "::error::chassis:=printed should say that the sensor positions are missing"
        echo "$OUT"
        exit 1
    fi
fi
echo "robot.launch.py OK"
