#!/usr/bin/env python3
"""
Gate 3 Verification & Benchmark Script:

1. Surrogate Benchmark (`--mode surrogate`, runs in ~2 seconds on host or container):
   - Evaluates 4 literature profiles (CLOSE 0.77m, ACQ 0.92m, HALL 1.20m, STRANGER 1.35m)
     over 18 encounters x 10 random seeds under:
       * B0_vanilla (d=0, v=0.60)
       * B0c_cautious (fixed d=1.35, v=0.25)
       * B0b_balanced (fixed d=0.92, v=0.38)
       * Rule_L1_L4 (self-correcting rule updater + safe exploration)
       * B4_Bayes_L1_L4 (non-LLM 2D Bayesian updater + safe exploration)
   - Reports preference recovery accuracy (|d_hat - d*|), reaction rates, episode completion times
     (comfort-vs-efficiency Pareto trade-off!), and L4 cold-start transfer to `common_area`.

2. Live 3D Gazebo + Nav2 Closed-Loop Confirmation (`--mode gazebo`, runs inside container):
   - Starts TWO distinct residents (`res_close`: 0.77m/0.38m/s and `res_stranger`: 1.35m/0.25m/s)
     from the SAME unpersonalized initial prior (d_0=1.00m, v_0=0.36m/s) with WristbandIdentityChannel.
   - Runs 6 back-to-back encounters per resident (12 episodes in ONE persistent Gazebo session)
     with `BayesianPreferenceUpdater`, demonstrating live online self-correction in 3D Gazebo + Nav2!
"""

import argparse
import json
import os
import time
from typing import Dict, Any, List

from social_memory.reaction_model import HiddenResidentProfile, make_profile_from_literature
from social_memory.identity_channel import WristbandChannelConfig, WristbandIdentityChannel
from social_memory.memory_store import HierarchicalSocialMemory
from social_memory.updaters import (
    StaticBaselinePolicy,
    RuleSelfCorrectingUpdater,
    BayesianPreferenceUpdater,
)
from social_memory.surrogate_2d import Fast2DSurrogate


def make_test_cohort() -> List[HiddenResidentProfile]:
     cohort = []
     for key in ("lit_close", "lit_acq", "lit_hall", "lit_stranger"):
         base = make_profile_from_literature(f"res_{key}", "agent1", key)
         # Allow non-fragile learning from neutral prior so recovery across all 4 profiles is tested
         cohort.append(
             HiddenResidentProfile(
                 resident_id=base.resident_id,
                 agent_name="agent1",
                 d_star=base.d_star,
                 v_star=base.v_star,
                 profile_key=key,
                 fragile=False,
             )
         )
     return cohort


def run_surrogate_gate3(out_dir: str) -> Dict[str, Any]:
    t0 = time.time()
    sim = Fast2DSurrogate()
    cohort = make_test_cohort()
    n_seeds = 10
    n_encounters = 18

    conditions = ["B0_vanilla", "B0b_balanced", "B0c_cautious", "Rule_Full", "B4_Bayes_Full"]
    summary_by_cond: Dict[str, Any] = {}
    total_eps_run = 0

    for cond in conditions:
        late_reactions = 0
        late_count = 0
        late_durations: List[float] = []
        final_d_by_profile: Dict[str, List[float]] = {p.profile_key: [] for p in cohort}
        final_v_by_profile: Dict[str, List[float]] = {p.profile_key: [] for p in cohort}
        cold_start_d_transfer: Dict[str, List[float]] = {p.profile_key: [] for p in cohort}

        for s in range(n_seeds):
            mem = HierarchicalSocialMemory(default_d_prior=1.05, default_v_prior=0.33)
            if cond == "B0_vanilla":
                pol = StaticBaselinePolicy(0.0, 0.60, enabled=False)
            elif cond == "B0b_balanced":
                pol = StaticBaselinePolicy(0.92, 0.38, enabled=True)
            elif cond == "B0c_cautious":
                pol = StaticBaselinePolicy(1.35, 0.25, enabled=True)
            elif cond == "Rule_Full":
                pol = RuleSelfCorrectingUpdater(mem)
            else:
                pol = BayesianPreferenceUpdater(mem)

            for prof in cohort:
                id_ch = WristbandIdentityChannel(
                    agent_to_resident={"agent1": prof.resident_id},
                    roster_ids=[p.resident_id for p in cohort],
                    seed=1000 * s + 17,
                    config=WristbandChannelConfig(dropout_prob=0.05, misid_prob=0.05),
                )
                for ep in range(n_encounters):
                    res = sim.run_episode(
                        scenario="corridor",
                        hidden_profile=prof,
                        policy=pol,
                        id_channel=id_ch,
                        seed=10000 * s + 100 * ep + cohort.index(prof),
                        evaluate_comfort=False,
                    )
                    total_eps_run += 1
                    # Evaluate converged steady-state over last 6 encounters (ep 12..17)
                    if ep >= n_encounters - 6:
                        late_count += 1
                        if res["ground_truth_reacted"]:
                            late_reactions += 1
                        late_durations.append(res["sim_duration_s"])

                if cond in ("Rule_Full", "B4_Bayes_Full"):
                    rec = mem.get_or_create_context_record(prof.resident_id, "corridor")
                    final_d_by_profile[prof.profile_key].append(rec.d_hat)
                    final_v_by_profile[prof.profile_key].append(rec.v_hat)
                    # Test L4 cold-start transfer into unseen "common_area"
                    cs_rec = mem.get_or_create_context_record(prof.resident_id, "common_area")
                    cold_start_d_transfer[prof.profile_key].append(cs_rec.d_hat)

        cond_entry: Dict[str, Any] = {
            "steady_state_reaction_rate": round(late_reactions / max(1, late_count), 4),
            "steady_state_mean_sim_duration_s": round(sum(late_durations) / max(1, len(late_durations)), 3),
        }
        if cond in ("Rule_Full", "B4_Bayes_Full"):
            recovered = {}
            for prof in cohort:
                ds = final_d_by_profile[prof.profile_key]
                vs = final_v_by_profile[prof.profile_key]
                cs = cold_start_d_transfer[prof.profile_key]
                mean_d = sum(ds) / len(ds)
                mean_v = sum(vs) / len(vs)
                recovered[prof.profile_key] = {
                    "true_d_star": prof.d_star,
                    "learned_d_hat_mean": round(mean_d, 3),
                    "abs_err_d_m": round(abs(mean_d - prof.d_star), 3),
                    "true_v_star": prof.v_star,
                    "learned_v_hat_mean": round(mean_v, 3),
                    "cold_start_common_area_d_init": round(sum(cs) / len(cs), 3),
                }
            cond_entry["profile_recovery"] = recovered
        summary_by_cond[cond] = cond_entry

    wall_s = time.time() - t0
    report = {
        "total_surrogate_episodes": total_eps_run,
        "wall_time_sec": round(wall_s, 3),
        "episodes_per_sec": round(total_eps_run / max(1e-6, wall_s), 1),
        "conditions": summary_by_cond,
    }
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "gate3_surrogate_report.json"), "w") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report, indent=2), flush=True)
    return report


def run_gazebo_closed_loop_gate3(out_dir: str) -> Dict[str, Any]:
    import rclpy
    from run_scenario_episode import ScenarioRunner

    os.makedirs(out_dir, exist_ok=True)
    rclpy.init()
    runner = ScenarioRunner(output_dir=out_dir)
    if not runner.wait_for_initial_topics():
        rclpy.shutdown()
        raise RuntimeError("Failed to receive initial topics in Gate 3 Gazebo session")

    # Both residents start at the exact same neutral prior (d_0=1.00m, v_0=0.36m/s)!
    mem = HierarchicalSocialMemory(default_d_prior=1.00, default_v_prior=0.36)
    updater = BayesianPreferenceUpdater(mem)

    residents = [
        ("res_close", "lit_close"),       # True: d*=0.77m, v*=0.38m/s
        ("res_stranger", "lit_stranger"), # True: d*=1.35m, v*=0.25m/s
    ]

    trajectory_log = []
    # Interleave 5 encounters for res_stranger and 5 encounters for res_close (10 total in 1 launch!)
    for enc_round in range(1, 6):
        for res_id, prof_key in residents:
            run_id = f"gate3_gz_{res_id}_r{enc_round}"
            seed = 400 + 10 * enc_round + (0 if res_id == "res_close" else 1)

            act = updater.select_action(res_id, "corridor", id_reliable=True)
            id_ch = WristbandIdentityChannel(
                agent_to_resident={"agent1": res_id},
                roster_ids=["res_close", "res_stranger"],
                seed=seed,
                config=WristbandChannelConfig(dropout_prob=0.0, misid_prob=0.0),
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
                d_hat=act.d_cmd,
                v_hat=act.v_cmd,
                per_agent_targets={"agent1": {"d_hat": act.d_cmd, "v_hat": act.v_cmd}},
                preference_reactions_enabled=True,
                hidden_profiles={"agent1": {"resident_id": res_id, "profile_key": prof_key}},
                id_channel=id_ch,
            )

            encs = summary.get("online_encounters", [])
            upd_res = {"status": "no_encounter"}
            if encs:
                from social_memory.encounter_logger import EncounterRecord
                rec_obj = EncounterRecord(**encs[0])
                upd_res = updater.update_from_encounter(rec_obj, act)

            ctx_after = mem.get_or_create_context_record(res_id, "corridor")
            trajectory_log.append({
                "round": enc_round,
                "resident_id": res_id,
                "true_profile": prof_key,
                "commanded_d": act.d_cmd,
                "commanded_v": act.v_cmd,
                "is_probe": act.is_probe,
                "achieved_d_min": round(summary["min_robot_human_dist"], 3),
                "achieved_v_close": round(encs[0]["v_close_max_mps"], 3) if encs else 0.0,
                "observed_reaction": encs[0]["observed_reaction"] if encs else False,
                "updated_d_hat": ctx_after.d_hat,
                "updated_v_hat": ctx_after.v_hat,
                "sim_duration_s": round(summary["sim_duration"], 2),
                "status": summary["nav2_final_status"],
                "update_event": upd_res.get("status"),
            })

    final_state = {
        uid: mem.get_or_create_context_record(uid, "corridor").to_dict()
        for uid, _ in residents
    }
    cold_start_common = {
        uid: mem.get_or_create_context_record(uid, "common_area").to_dict()
        for uid, _ in residents
    }

    report = {
        "initial_shared_prior": {"d_0": 1.00, "v_0": 0.36},
        "episodes": trajectory_log,
        "final_corridor_estimates": final_state,
        "l4_cold_start_common_area": cold_start_common,
    }
    with open(os.path.join(out_dir, "gate3_gazebo_closed_loop_report.json"), "w") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report, indent=2), flush=True)
    runner.destroy_node()
    rclpy.shutdown()
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", required=True, choices=["surrogate", "gazebo"])
    parser.add_argument(
        "--output-dir",
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "evaluation_results", "gate3_verification"),
    )
    args = parser.parse_args()

    if args.mode == "surrogate":
        run_surrogate_gate3(args.output_dir)
    else:
        run_gazebo_closed_loop_gate3(args.output_dir)


if __name__ == "__main__":
    main()
