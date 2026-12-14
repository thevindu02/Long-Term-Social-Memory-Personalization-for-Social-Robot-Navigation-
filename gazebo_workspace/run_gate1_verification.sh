#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /home/rosdev/gazebo_workspace/install/setup.bash

echo "=== 1. Pre-Session Cleanup ==="
pkill -9 -f 'ros2' || true
pkill -9 -f 'ign' || true
pkill -9 -f 'ruby' || true
pkill -9 -f 'parameter_bridge' || true
pkill -9 -f 'component_container' || true
pkill -9 -f 'hunav' || true
pkill -9 -f 'proxemic_speed_governor' || true
sleep 2

cleanup() {
    echo "=== Post-Session Cleanup ==="
    kill -9 $SIM_PID 2>/dev/null || true
    pkill -9 -f 'ros2' || true
    pkill -9 -f 'ign' || true
    pkill -9 -f 'ruby' || true
    pkill -9 -f 'parameter_bridge' || true
    pkill -9 -f 'component_container' || true
    pkill -9 -f 'hunav' || true
    pkill -9 -f 'proxemic_speed_governor' || true
}
trap cleanup EXIT

echo "=== 2. Launching Single Persistent Gazebo + Nav2 Session ==="
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{time}] [{name}] [{severity}]: {message}"
ros2 launch social_nav_env hunav_env_launch.py headless:=True record_sim:=False configuration_file:=scenario_corridor.yaml > /tmp/gate1_launch.log 2>&1 &
SIM_PID=$!

echo "=== 3. Running Gate 1 Multi-Episode Verification ==="
python3 -u /home/rosdev/gazebo_workspace/verify_gate1_actuator.py
