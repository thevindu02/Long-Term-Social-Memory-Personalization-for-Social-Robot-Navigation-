"""
Deterministic seed-driven episode parameter sampler & configuration loader.
Reads configs/experiment.yaml as the single source of truth.
"""

import os
import random
from typing import Dict, Any
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG_PATH = os.path.join(HERE, "configs", "experiment.yaml")


def load_experiment_config(config_path: str = DEFAULT_CONFIG_PATH) -> Dict[str, Any]:
    with open(config_path, "r") as f:
        return yaml.safe_load(f)


def sample_episode_variation(
    cfg: Dict[str, Any],
    scenario: str,
    seed: int,
    randomize: bool = False,
    explicit_jitter: float = 0.0,
) -> Dict[str, Any]:
    """
    Deterministically samples start poses, human walking speeds, and dispatch jitter
    from `seed` when `randomize=True`. Returns exact nominal parameters when `randomize=False`.
    """
    sc = cfg["scenarios"][scenario]
    sv = cfg["seed_variation"]
    rng = random.Random(int(seed))

    rx0, ry0, ryaw0 = [float(v) for v in sc["robot_start"]]
    rgx, rgy, rgyaw = [float(v) for v in sc["robot_goal"]]

    if randomize:
        rj = float(sv["robot_start_jitter_xy_m"])
        rx0 += rng.uniform(-rj, rj)
        ry0 += rng.uniform(-rj, rj)

    jitter = float(explicit_jitter)
    if jitter < 0.0:
        j_lo, j_hi = [float(v) for v in sv["dispatch_jitter_range_s"]]
        jitter = rng.uniform(j_lo, j_hi) if randomize else 0.0

    humans_sampled: Dict[str, Dict[str, Any]] = {}
    hj = float(sv["human_pos_jitter_xy_m"])
    spd_lo, spd_hi = [float(v) for v in sv["human_speed_scale_range"]]

    for h_name, h_cfg in sc["humans"].items():
        hx, hy, hyaw = [float(v) for v in h_cfg["start"]]
        gx, gy = [float(v) for v in h_cfg["goal"]]
        nom_spd = float(h_cfg["nominal_speed_mps"])

        if randomize:
            hx += rng.uniform(-hj, hj)
            hy += rng.uniform(-hj, hj)
            if "pos_bounds_y" in h_cfg:
                lo_y, hi_y = [float(v) for v in h_cfg["pos_bounds_y"]]
                hy = max(lo_y, min(hi_y, hy))
            if "pos_bounds_x" in h_cfg:
                lo_x, hi_x = [float(v) for v in h_cfg["pos_bounds_x"]]
                hx = max(lo_x, min(hi_x, hx))
            spd = nom_spd * rng.uniform(spd_lo, spd_hi)
        else:
            spd = nom_spd

        humans_sampled[h_name] = {
            "id": int(h_cfg["id"]),
            "start": (round(hx, 4), round(hy, 4), round(hyaw, 4)),
            "goal": (round(gx, 4), round(gy, 4)),
            "goal_radius": float(h_cfg.get("goal_radius", 0.5)),
            "desired_velocity": round(spd, 4),
            "completion_axis": h_cfg["completion_axis"],
            "completion_threshold": float(h_cfg["completion_threshold"]),
        }

    return {
        "scenario": scenario,
        "seed": int(seed),
        "randomized": bool(randomize),
        "robot_start": (round(rx0, 4), round(ry0, 4), round(ryaw0, 4)),
        "robot_goal": (round(rgx, 4), round(rgy, 4), round(rgyaw, 4)),
        "baseline_park_pose": tuple(float(v) for v in sc["baseline_park_pose"]),
        "jitter": round(jitter, 4),
        "humans": humans_sampled,
    }
