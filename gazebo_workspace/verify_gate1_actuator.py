#!/usr/bin/env python3
"""
Gate 1 Persistent-Session Verification Script (runs inside the ROS 2 container).

Within a SINGLE Gazebo + Nav2 launch (testing persistent in-place resets):
1. Sweeps target distance d_hat in [0.0 (B0), 0.77, 1.05, 1.35] m at fixed v_hat=0.55 m/s
   to verify monotonic achieved clearance d_min without choking walls.
2. Sweeps target closing speed v_hat in [0.22, 0.35, 0.55] m/s to verify controllable
   closing speed tracking.
3. Runs 2 seeded variations (seed=101, seed=102 with randomize_seed=True) to verify
   that seeds genuinely vary initial conditions & speeds and git_commit + amcl_pose are logged.
"""

import json
import os
import sys
import time
import rclpy

from run_scenario_episode import ScenarioRunner


def main():
    out_dir = "/home/rosdev/gazebo_workspace/evaluation_results/gate1_verification"
    os.makedirs(out_dir, exist_ok=True)

    rclpy.init()
    runner = ScenarioRunner(output_dir=out_dir)
    if not runner.wait_for_initial_topics():
        rclpy.shutdown()
        sys.exit(1)

    t0_session = time.time()
    results = []

    # 1. Distance controllability sweep (corridor, same seed, fixed v_hat=0.55)
    d_sweep = [
        ("gate1_d_B0", False, 0.0, 0.60, 42, False),
        ("gate1_d_077", True, 0.77, 0.55, 42, False),
        ("gate1_d_110", True, 1.10, 0.55, 42, False),
        ("gate1_d_135", True, 1.35, 0.55, 42, False),
    ]
    # 2. Speed controllability sweep (corridor, fixed d_hat=0.77 so robot passes closely along corridor)
    v_sweep = [
        ("gate1_v_022", True, 0.77, 0.22, 42, False),
        ("gate1_v_035", True, 0.77, 0.35, 42, False),
        ("gate1_v_055", True, 0.77, 0.55, 42, False),
    ]
    # 3. Seed variation check
    seed_runs = [
        ("gate1_seed_101", True, 1.10, 0.35, 101, True),
        ("gate1_seed_102", True, 1.10, 0.35, 102, True),
    ]

    plan = d_sweep + v_sweep + seed_runs
    for idx, (run_id, act_en, d_hat, v_hat, seed, rand_seed) in enumerate(plan, 1):
        print(f"\n>>> [Persistent Session {idx}/{len(plan)}] {run_id} <<<", flush=True)
        summary = runner.run_single_episode(
            scenario="corridor",
            mode="robot_present",
            run_id=run_id,
            seed=seed,
            jitter=0.0,
            timeout_sec=75.0,
            randomize_seed=rand_seed,
            reset_agents_in_place=True,
            actuator_enabled=act_en,
            d_hat=d_hat,
            v_hat=v_hat,
        )
        hr = summary["profiles"]["lit_stranger"]["human_results"]["agent1"]
        results.append({
            "run_id": run_id,
            "actuator_enabled": act_en,
            "d_hat": d_hat,
            "v_hat": v_hat,
            "seed": seed,
            "randomized_seed": rand_seed,
            "status": summary["nav2_final_status"],
            "min_dist_m": round(summary["min_robot_human_dist"], 3),
            "max_closing_speed_mps": round(hr["max_approach_speed"], 3),
            "sim_duration_s": round(summary["sim_duration"], 2),
            "wall_duration_s": round(summary["wall_duration"], 2),
            "mean_rtf": round(summary["mean_rtf"], 3),
            "git_commit": summary["git_commit"],
            "amcl_logged": summary["amcl_final_pose"] is not None,
            "human_sampled_speed": summary["sampled_variation"]["humans"]["agent1"]["desired_velocity"],
            "human_sampled_start": summary["sampled_variation"]["humans"]["agent1"]["start"],
        })

    total_wall = time.time() - t0_session
    report = {
        "total_episodes": len(results),
        "total_session_wall_sec": round(total_wall, 2),
        "mean_wall_per_episode_sec": round(total_wall / len(results), 2),
        "episodes": results,
    }
    report_path = os.path.join(out_dir, "gate1_report.json")
    with open(report_path, "w") as f:
        json.dump(report, f, indent=2)

    print("\n================ GATE 1 VERIFICATION REPORT ================", flush=True)
    print(json.dumps(report, indent=2), flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
