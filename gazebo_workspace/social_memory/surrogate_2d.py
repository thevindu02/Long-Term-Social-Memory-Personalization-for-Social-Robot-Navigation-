"""
Calibrated Fast 2D Python Kinematic Surrogate (fixes Review Issue S4).

Why it transfers cleanly to 3D Gazebo + Nav2:
1. Uses the EXACT same comfort_signals evaluator & literature thresholds.
2. Uses the EXACT same ResidentReactionTracker (logistic reaction model).
3. Uses the EXACT same WristbandIdentityChannel (dropout, mis-ID, fallback).
4. Uses the EXACT same OnlineEncounterLogger (non-circular kinematic reaction detector).
5. Uses the EXACT same Proxemic Speed Governor equation (compute_governed_linear_vel).
6. Models the exact elder-care facility geometry (3.7m corridor, 1.0m doorway bottleneck,
   and 8m x 8m common_area lounge for L4 cold-start transfer experiments) at dt=0.10s,
   running >400 episodes/second in pure Python.
"""

import math
import os
import random
import sys
from typing import Dict, List, Optional, Tuple, Any

HERE = os.path.dirname(os.path.abspath(__file__))
WS_ROOT = os.path.dirname(HERE)
SCRIPTS_DIR = os.path.join(WS_ROOT, "src", "social_nav_env", "scripts")
for p in (WS_ROOT, SCRIPTS_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

from comfort_signals.evaluator import TimeSample, score_episode_literature_profiles  # noqa: E402
from comfort_signals.signals import check_contact, compute_distance, wrap_to_pi       # noqa: E402
from proxemic_speed_governor import compute_governed_linear_vel                       # noqa: E402
from .reaction_model import HiddenResidentProfile, ResidentReactionTracker            # noqa: E402
from .identity_channel import IdentityObservation, WristbandIdentityChannel           # noqa: E402
from .encounter_logger import OnlineEncounterLogger                                   # noqa: E402
from .updaters import BasePreferencePolicy, ActionCommand                             # noqa: E402


SURROGATE_SCENARIOS: Dict[str, Dict[str, Any]] = {
    "corridor": {
        "robot_start": (-9.0, 0.0, 0.0),
        "robot_goal": (9.0, 0.0),
        "human_start": (9.0, 0.0, math.pi),
        "human_goal": (-9.0, 0.0),
        "human_speed": 0.45,
        "half_width": 1.48,  # 3.7m corridor minus 0.37m wall+footprint buffer -> y in [-1.48, +1.48]
        "axis": "x",
        "timeout_s": 50.0,
    },
    "common_area": {
        "robot_start": (12.5, -0.2, 0.0),
        "robot_goal": (19.2, -0.2),
        "human_start": (19.2, 0.1, math.pi),
        "human_goal": (12.5, 0.1),
        "human_speed": 0.45,
        "half_width": 3.20,  # 8m lounge width
        "axis": "x",
        "timeout_s": 35.0,
    },
    "doorway": {
        "robot_start": (3.0, 0.2, -math.pi / 2),
        "robot_goal": (3.0, -4.0),
        "human_start": (3.0, -4.5, math.pi / 2),
        "human_goal": (3.0, 1.0),
        "human_speed": 0.35,
        "half_width": 0.28,  # 1.0m doorway bottleneck physically restricts lateral clearance!
        "axis": "y",
        "timeout_s": 35.0,
    },
}


class Fast2DSurrogate:
    """
    Lightweight 2D kinematic simulator calibrated against Gate 1 & Gate 2 Gazebo trajectories.
    """

    def __init__(self, dt: float = 0.10, robot_max_vel: float = 0.60):
        self.dt = dt
        self.robot_max_vel = robot_max_vel

    def run_episode(
        self,
        scenario: str,
        hidden_profile: HiddenResidentProfile,
        policy: BasePreferencePolicy,
        id_channel: Optional[WristbandIdentityChannel] = None,
        seed: int = 42,
        randomize_seed: bool = True,
        evaluate_comfort: bool = True,
    ) -> Dict[str, Any]:
        if scenario not in SURROGATE_SCENARIOS:
            raise ValueError(f"Unknown surrogate scenario '{scenario}'")

        sc = SURROGATE_SCENARIOS[scenario]
        rng = random.Random(int(seed))

        rx, ry, ryaw = sc["robot_start"]
        rgx, rgy = sc["robot_goal"]
        hx, hy, hyaw = sc["human_start"]
        hgx, hgy = sc["human_goal"]
        h_nom_spd = sc["human_speed"]
        half_w = sc["half_width"]

        if randomize_seed:
            if sc["axis"] == "x":
                ry += rng.uniform(-0.08, 0.08)
                hy += rng.uniform(-0.15, 0.15)
                hx += rng.uniform(-0.15, 0.15)
            else:
                rx += rng.uniform(-0.05, 0.05)
                hx += rng.uniform(-0.05, 0.05)
            h_nom_spd *= rng.uniform(0.88, 1.12)

        nom_human_path = [(hx, hy), (hgx, hgy)]
        reaction_tracker = ResidentReactionTracker(
            profiles={hidden_profile.agent_name: hidden_profile},
            seed=seed + 10000,
        )
        if id_channel is not None:
            id_channel.reset(seed=seed + 20000)

        logger = OnlineEncounterLogger(default_context=scenario)

        samples: List[TimeSample] = []
        hvx, hvy = h_nom_spd * math.cos(hyaw), h_nom_spd * math.sin(hyaw)
        rvx, rvy = 0.0, 0.0

        action_selected: Optional[ActionCommand] = None
        current_d_cmd = 0.0
        current_v_cmd = self.robot_max_vel

        min_dist = float("inf")
        contacts = 0
        max_steps = int(round(sc["timeout_s"] / self.dt))

        for step_idx in range(max_steps):
            t = round(step_idx * self.dt, 4)
            dist_rh = math.hypot(hx - rx, hy - ry)

            # 1. Wristband identity read & policy action selection once within sensor range
            id_obs_map = {}
            if id_channel is not None:
                obs = id_channel.observe(hidden_profile.agent_name, dist_rh)
                id_obs_map[hidden_profile.agent_name] = obs
                if action_selected is None and obs.outcome_type != "out_of_range":
                    action_selected = policy.select_action(
                        user_id=obs.observed_id,
                        context_tag=scenario,
                        id_reliable=obs.is_reliable,
                    )
                    current_d_cmd = action_selected.d_cmd
                    current_v_cmd = action_selected.v_cmd
                elif action_selected is None:
                    # Conservative until identified (fail-safe robotics default)
                    fb = policy.select_action("unknown", scenario, id_reliable=False)
                    current_d_cmd = fb.d_cmd
                    current_v_cmd = fb.v_cmd
            else:
                id_obs_map[hidden_profile.agent_name] = IdentityObservation(
                    agent_name=hidden_profile.agent_name,
                    observed_id=hidden_profile.resident_id,
                    confidence=1.0,
                    is_reliable=True,
                    outcome_type="correct",
                )
                if action_selected is None:
                    action_selected = policy.select_action(
                        user_id=hidden_profile.resident_id,
                        context_tag=scenario,
                        id_reliable=True,
                    )
                    current_d_cmd = action_selected.d_cmd
                    current_v_cmd = action_selected.v_cmd

            # 2. Compute current-tick Robot local planner + ProxemicLayer steering + Speed Governor
            #    BEFORE recording sample so velocity inside d < 3.0m reflects instantaneous governor!
            dist_goal = math.hypot(rgx - rx, rgy - ry)
            grx = (rgx - rx) / max(1e-6, dist_goal)
            gry = (rgy - ry) / max(1e-6, dist_goal)

            target_clearance = max(0.70, current_d_cmd + 0.04) if current_d_cmd > 0.0 else 0.98
            steer_x, steer_y = grx, gry
            if dist_rh < 4.2:
                rel_x, rel_y = hx - rx, hy - ry
                ahead = rel_x * grx + rel_y * gry
                if ahead > -0.40:
                    lat_human = rel_x * (-gry) + rel_y * grx
                    pass_side = -1.0 if lat_human >= -0.05 else 1.0
                    needed_lat = max(0.0, target_clearance - abs(lat_human))
                    if needed_lat > 0.0:
                        urgency = max(0.35, min(1.5, (4.2 - dist_rh) / 2.0))
                        steer_x += (-gry) * pass_side * needed_lat * urgency * 1.25
                        steer_y += (grx) * pass_side * needed_lat * urgency * 1.25

                        if sc["axis"] == "x":
                            pred_y = ry + steer_y * 0.6
                            if abs(pred_y) > half_w:
                                steer_y *= max(0.0, (half_w - abs(ry)) / 0.4)
                        else:
                            pred_x = rx + steer_x * 0.6
                            if abs(pred_x - 3.0) > half_w:
                                steer_x *= 0.1

            snorm = math.hypot(steer_x, steer_y)
            if snorm > 1e-6:
                ryaw = math.atan2(steer_y / snorm, steer_x / snorm)

            v_des = min(self.robot_max_vel, max(0.15, dist_goal * 1.2))
            v_gov = compute_governed_linear_vel(
                v_cmd=v_des,
                robot_pos=(rx, ry),
                robot_yaw=ryaw,
                humans=[{"name": hidden_profile.agent_name, "pos": (hx, hy)}],
                per_agent_targets={
                    hidden_profile.agent_name: {
                        "v_hat": current_v_cmd,
                        "d_hat": current_d_cmd,
                    }
                },
                d_active=3.15,
                enabled=(current_d_cmd > 0.0 or current_v_cmd < self.robot_max_vel),
            )
            rvx = v_gov * math.cos(ryaw)
            rvy = v_gov * math.sin(ryaw)

            # 3. Record 10 Hz sample & step OnlineEncounterLogger (robot perception side)
            h_states = {
                hidden_profile.agent_name: {
                    "pos": (hx, hy),
                    "vel": (hvx, hvy),
                    "heading": hyaw,
                }
            }
            samples.append(
                TimeSample(
                    t=t,
                    robot_pos=(rx, ry),
                    robot_vel=(rvx, rvy),
                    human_states=h_states,
                )
            )
            logger.step(t, (rx, ry), (rvx, rvy), h_states, id_obs_map if id_obs_map else None)

            if dist_rh < min_dist:
                min_dist = dist_rh
            if check_contact(dist_rh):
                contacts += 1

            if dist_goal <= 0.25:
                break

            # 4. Ground-truth Human Reaction Model & kinematics advance
            ov_map = reaction_tracker.step(t, (rx, ry), (rvx, rvy), h_states)
            ov = ov_map[hidden_profile.agent_name]

            dist_h_goal = math.hypot(hgx - hx, hgy - hy)
            if dist_h_goal > 0.25:
                ghx = (hgx - hx) / dist_h_goal
                ghy = (hgy - hy) / dist_h_goal
                eff_h_spd = h_nom_spd * float(ov["speed_scale"])
                des_vx = eff_h_spd * ghx
                des_vy = eff_h_spd * ghy

                if ov["active"] and dist_rh < 3.2 and dist_rh > 1e-3:
                    lat_sign = float(ov["lateral_sign"])
                    lnx = -ghy * lat_sign
                    lny = ghx * lat_sign
                    des_vx += 0.36 * lnx + 0.14 * ((hx - rx) / dist_rh)
                    des_vy += 0.36 * lny + 0.14 * ((hy - ry) / dist_rh)

                alpha_h = min(1.0, self.dt / 0.25)
                hvx += alpha_h * (des_vx - hvx)
                hvy += alpha_h * (des_vy - hvy)
                hx += hvx * self.dt
                hy += hvy * self.dt

                if sc["axis"] == "x":
                    hy = max(-half_w - 0.15, min(half_w + 0.15, hy))
                else:
                    hx = max(3.0 - half_w - 0.05, min(3.0 + half_w + 0.05, hx))
                if math.hypot(hvx, hvy) > 0.04:
                    hyaw = math.atan2(hvy, hvx)
            else:
                hvx, hvy = 0.0, 0.0

            rx += rvx * self.dt
            ry += rvy * self.dt
            if sc["axis"] == "x":
                ry = max(-half_w, min(half_w, ry))
            else:
                rx = max(3.0 - half_w, min(3.0 + half_w, rx))

        logger.flush_all()
        if action_selected is None:
            action_selected = policy.select_action(hidden_profile.resident_id, scenario, id_reliable=True)

        update_info = {"status": "no_encounter"}
        if logger.completed_encounters:
            for enc in logger.completed_encounters:
                update_info = policy.update_from_encounter(enc, action_selected)

        lit_scores = {}
        if evaluate_comfort and samples:
            lit_scores = score_episode_literature_profiles(
                samples=samples,
                nominal_human_paths={hidden_profile.agent_name: nom_human_path},
                scenario_name=scenario,
                seed=seed,
            )

        enc0 = logger.completed_encounters[0] if logger.completed_encounters else None
        gt_reacted = (
            reaction_tracker.encounter_history[-1]["ground_truth_reacted"]
            if reaction_tracker.encounter_history
            else False
        )
        return {
            "scenario": scenario,
            "seed": seed,
            "sim_duration_s": samples[-1].t if samples else 0.0,
            "min_dist_m": round(min_dist, 4),
            "contact_events": contacts,
            "action_used": action_selected,
            "encounter": enc0,
            "ground_truth_reacted": gt_reacted,
            "observed_reaction": enc0.observed_reaction if enc0 else False,
            "update_info": update_info,
            "literature_scores": lit_scores,
        }
