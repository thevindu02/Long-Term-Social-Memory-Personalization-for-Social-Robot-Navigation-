#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /home/rosdev/gazebo_workspace/install/setup.bash
export PYTHONPATH="/home/rosdev/gazebo_workspace:${PYTHONPATH}"

kill_sim() {
    kill -9 $SIM_PID 2>/dev/null || true
    pkill -9 -f 'ros2' || true
    pkill -9 -f 'ign' || true
    pkill -9 -f 'ruby' || true
    pkill -9 -f 'parameter_bridge' || true
    pkill -9 -f 'component_container' || true
    pkill -9 -f 'hunav' || true
    pkill -9 -f 'proxemic_speed_governor' || true
    pkill -9 -f 'reaction_environment_node' || true
    sleep 2
}
trap kill_sim EXIT

rm -f /home/rosdev/gazebo_workspace/evaluation_results/gate2_verification/gate2_report.json

echo "=== Phase A: Gate 2 Corridor Profile Separation & Dropout Fallback (7 episodes, 1 launch) ==="
kill_sim
ros2 launch social_nav_env hunav_env_launch.py headless:=True record_sim:=False configuration_file:=scenario_corridor.yaml > /tmp/gate2_corridor.log 2>&1 &
SIM_PID=$!
python3 -u /home/rosdev/gazebo_workspace/verify_gate2_reaction_logger.py --phase corridor

echo "=== Phase B: Gate 2 Doorway Constrained Encounter Detection (1 episode) ==="
kill_sim
ros2 launch social_nav_env hunav_env_launch.py headless:=True record_sim:=False configuration_file:=scenario_doorway.yaml > /tmp/gate2_doorway.log 2>&1 &
SIM_PID=$!
python3 -u /home/rosdev/gazebo_workspace/verify_gate2_reaction_logger.py --phase doorway
