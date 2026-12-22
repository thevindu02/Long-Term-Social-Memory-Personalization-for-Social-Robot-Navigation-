#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /home/rosdev/gazebo_workspace/install/setup.bash
export PYTHONPATH="/home/rosdev/gazebo_workspace:${PYTHONPATH}"

cleanup() {
    kill -9 $SIM_PID 2>/dev/null || true
    pkill -9 -f 'ros2' || true
    pkill -9 -f 'ign' || true
    pkill -9 -f 'ruby' || true
    pkill -9 -f 'parameter_bridge' || true
    pkill -9 -f 'component_container' || true
    pkill -9 -f 'hunav' || true
    pkill -9 -f 'proxemic_speed_governor' || true
    pkill -9 -f 'reaction_environment_node' || true
}
trap cleanup EXIT

cleanup
sleep 2

echo "=== Launching Persistent Gazebo + Nav2 Session for Gate 3 Closed-Loop Personalization ==="
ros2 launch social_nav_env hunav_env_launch.py headless:=True record_sim:=False configuration_file:=scenario_corridor.yaml > /tmp/gate3_gazebo.log 2>&1 &
SIM_PID=$!

python3 -u /home/rosdev/gazebo_workspace/verify_gate3_memory.py --mode gazebo --output-dir /home/rosdev/gazebo_workspace/evaluation_results/gate3_verification
