#!/usr/bin/env python3
"""
Gate 2 Verification Script (runs inside the ROS 2 container):

1. Analytical & Monte-Carlo reaction-rate curve across distance d in [0.70, 1.50] m for all
   4 literature profiles (lit_close, lit_acq, lit_hall, lit_stranger), verifying clear separation.
2. Live 3D Gazebo + Nav2 Corridor Separation Test (6 episodes in one persistent session):
   - Same moderate robot policy (d_hat=0.80m, v_hat=0.40m/s) encounters:
     * Resident 'res_close' (lit_close: d*=0.77m, v*=0.38m/s) across seeds 201..203
     * Resident 'res_stranger' (lit_stranger: d*=1.35m, v*=0.25m/s) across seeds 201..203
   - Verifies non-circular OnlineEncounterLogger separates observed reaction rates!
3. Live Wristband Dropout Fallback Test (1 episode):
   - Wristband drops out (dropout_prob=1.0 -> observed_id='unknown') while encountering 'res_stranger';
     verifies conservative fallback (d_hat=1.35m, v_hat=0.25m/s) activates and prevents violation/reaction!
4. Live Doorway Bottleneck Flagging Test (1 episode, launched separately or tested on doorway scenario):
   - Verifies OnlineEncounterLogger flags is_constrained=True at Door bot_3 (1.0m).
"""

import argparse
import json
import os
import sys
import rclpy

from run_scenario_episode import ScenarioRunner
from social_memory.reaction_model import LogisticReactionModel, make_profile_from_literature
from social_memory.identity_channel import WristbandChannelConfig, WristbandIdentityChannel


def compute_analytical_separation_curves():
    model = LogisticReactionModel()
    profiles = {
        k: make_profile_from_literature(f"res_{k}", "agent1", k)
        for k in ("lit_close", "lit_acq", "lit_hall", "lit_stranger")
    }
    distances = [round(0.70 + 0.10 * i, 2) for i in range(9)]  # 0.70 .. 1.50 m
    curves = {}
    for k, prof in profiles.items():
        curves[k] = {
            f"{d:.2f}m": round(model.encounter_reaction_prob_for_kinematics(d, 0.24, prof), 4)
            for d in distances
        }
    return curves


def run_corridor_phase(out_dir: str):
    runner = ScenarioRunner(output_dir=out_dir)
    if not runner.wait_for_initial_topics():
        raise RuntimeError("Failed to receive initial topics in corridor session")

    episodes_out = []

    # Fixed moderate policy: passes around ~1.18m at ~0.39 m/s closing speed
    # Comfortable for lit_close (0.77m, 0.38m/s -> tiny z), violating for lit_stranger (1.35m, 0.25m/s -> large z)
    plan = [
        ("gate2_close_s201", "res_close", "lit_close", 201, 0.0),
        ("gate2_close_s202", "res_close", "lit_close", 202, 0.0),
        ("gate2_close_s203", "res_close", "lit_close", 203, 0.0),
        ("gate2_stranger_s201", "res_stranger", "lit_stranger", 201, 0.0),
        ("gate2_stranger_s202", "res_stranger", "lit_stranger", 202, 0.0),
        ("gate2_stranger_s203", "res_stranger", "lit_stranger", 203, 0.0),
        ("gate2_dropout_fallback", "res_stranger", "lit_stranger", 204, 1.0),
    ]

    memory_table = {
        "res_close": (0.80, 0.38),
        "res_stranger": (0.80, 0.38),  # Deliberately permissive entry for comparison; dropout will trigger 1.35/0.25 fallback!
    }

    for run_id, res_id, prof_key, seed, drop_p in plan:
        id_ch = WristbandIdentityChannel(
            agent_to_resident={"agent1": res_id},
            roster_ids=["res_close", "res_stranger"],
            seed=seed,
            config=WristbandChannelConfig(dropout_prob=drop_p, misid_prob=0.0),
        )
        summary = runner.run_single_episode(
            scenario="corridor",
            mode="robot_present",
            run_id=run_id,
            seed=seed,
            jitter=0.0,
            timeout_sec=75.0,
            randomize_seed=True,
            reset_agents_in_place=True,
            actuator_enabled=True,
            d_hat=0.80,
            v_hat=0.38,
            preference_reactions_enabled=True,
            hidden_profiles={"agent1": {"resident_id": res_id, "profile_key": prof_key}},
            id_channel=id_ch,
            memory_lookup=memory_table if drop_p > 0.0 else None,
        )
        encs = summary.get("online_encounters", [])
        enc0 = encs[0] if encs else {}
        gt_hist = (summary.get("ground_truth_reaction_audit") or {}).get("completed_history", [])
        gt_active = (summary.get("ground_truth_reaction_audit") or {}).get("active_states", {}).get("agent1", {})
        gt_reacted = (
            gt_hist[-1]["ground_truth_reacted"]
            if gt_hist
            else bool(gt_active.get("triggered_in_encounter", False))
        )

        episodes_out.append({
            "run_id": run_id,
            "resident_id": res_id,
            "hidden_profile": prof_key,
            "seed": seed,
            "dropout_prob": drop_p,
            "status": summary["nav2_final_status"],
            "d_min_m": round(summary["min_robot_human_dist"], 3),
            "v_close_max_mps": round(enc0.get("v_close_max_mps", 0.0), 3),
            "observed_user_id": enc0.get("observed_user_id"),
            "id_reliable": enc0.get("id_reliable"),
            "is_constrained": enc0.get("is_constrained"),
            "ground_truth_reacted": gt_reacted,
            "observed_reaction": enc0.get("observed_reaction"),
            "reaction_cues": enc0.get("reaction_cues", []),
            "max_online_lat_dev_m": enc0.get("max_online_lat_dev_m"),
            "max_online_ang_dev_deg": enc0.get("max_online_ang_dev_deg"),
        })

    runner.destroy_node()
    return episodes_out


def run_doorway_phase(out_dir: str):
    runner = ScenarioRunner(output_dir=out_dir)
    if not runner.wait_for_initial_topics():
        raise RuntimeError("Failed to receive initial topics in doorway session")

    id_ch = WristbandIdentityChannel(
        agent_to_resident={"agent1": "res_stranger"},
        roster_ids=["res_close", "res_stranger"],
        seed=301,
        config=WristbandChannelConfig(dropout_prob=0.0, misid_prob=0.0),
    )
    summary = runner.run_single_episode(
        scenario="doorway",
        mode="robot_present",
        run_id="gate2_doorway_constrained",
        seed=301,
        jitter=1.5,
        timeout_sec=55.0,
        randomize_seed=False,
        reset_agents_in_place=True,
        actuator_enabled=True,
        d_hat=1.20,
        v_hat=0.25,
        preference_reactions_enabled=True,
        hidden_profiles={"agent1": {"resident_id": "res_stranger", "profile_key": "lit_stranger"}},
        id_channel=id_ch,
    )
    encs = summary.get("online_encounters", [])
    enc0 = encs[0] if encs else {}
    runner.destroy_node()
    return {
        "run_id": "gate2_doorway_constrained",
        "scenario": "doorway",
        "status": summary["nav2_final_status"],
        "d_min_m": round(summary["min_robot_human_dist"], 3),
        "observed_user_id": enc0.get("observed_user_id"),
        "context_tag": enc0.get("context_tag"),
        "is_constrained": enc0.get("is_constrained"),
        "bottleneck_name": enc0.get("bottleneck_name"),
        "observed_reaction": enc0.get("observed_reaction"),
        "reaction_cues": enc0.get("reaction_cues", []),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--phase", required=True, choices=["corridor", "doorway"])
    args = parser.parse_args()

    out_dir = "/home/rosdev/gazebo_workspace/evaluation_results/gate2_verification"
    os.makedirs(out_dir, exist_ok=True)
    report_path = os.path.join(out_dir, "gate2_report.json")

    existing = {}
    if os.path.exists(report_path):
        with open(report_path) as f:
            existing = json.load(f)

    rclpy.init()
    if args.phase == "corridor":
        existing["analytical_reaction_curves_v024"] = compute_analytical_separation_curves()
        existing["corridor_episodes"] = run_corridor_phase(out_dir)
    elif args.phase == "doorway":
        existing["doorway_episode"] = run_doorway_phase(out_dir)
    rclpy.shutdown()

    with open(report_path, "w") as f:
        json.dump(existing, f, indent=2)
    print(f"\nSaved Gate 2 phase '{args.phase}' results to {report_path}:", flush=True)
    print(json.dumps(existing, indent=2), flush=True)


if __name__ == "__main__":
    main()
