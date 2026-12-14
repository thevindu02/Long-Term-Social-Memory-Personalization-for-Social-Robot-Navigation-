#!/usr/bin/env python3
"""
Offline re-scoring of the recorded Phase-1 batch trajectories (10 episodes) against
LITERATURE-DERIVED comfort thresholds, plus approach-direction analysis.

No new simulation is run. Inputs: evaluation_results/trajectory_*_robot_present_{corridor,doorway}_jXX.json
Outputs: evaluation_results/literature_rescore.json, literature_rescore.csv, figure_literature_rescore.png (if matplotlib)

Distance thresholds (center-to-center, metres) -- see paper Table I for sources:
  CLOSE    0.77  low-distance culture, stranger (Sorokowska et al. 2017, Argentina; verify exact value)
  ACQ      0.92  global mean personal distance, acquaintance (Sorokowska et al. 2017)
  HALL     1.20  Hall (1966) personal/social boundary
  STRANGER 1.35  global mean social distance, stranger (Sorokowska et al. 2017)
Approach speed thresholds (m/s): Butler & Agah (2001) comfortable band 0.25-0.38; 1.0 uncomfortable.
"""
import json, math, glob, os, csv

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "evaluation_results")

DIST_PROFILES = {"CLOSE": 0.77, "ACQ": 0.92, "HALL": 1.20, "STRANGER": 1.35}
SPEED_THRESH = {"v_low": 0.25, "v_high": 0.38}
D_ACTIVE = 3.0         # interaction gate (m), same as comfort_signals default
MIN_HUMAN_SPEED = 0.05 # below this the human heading is undefined (m/s)
MAX_DT = 0.5           # ignore gaps larger than this when integrating time


def load(path):
    with open(path) as f:
        return json.load(f)


def analyse(traj):
    s = traj["samples"]
    out = {k: 0.0 for k in DIST_PROFILES}
    speed_time = {k: 0.0 for k in SPEED_THRESH}
    sector_time = {"frontal": 0.0, "oblique": 0.0, "side_rear": 0.0, "undefined": 0.0}
    min_d, max_v, bearing_at_min = float("inf"), 0.0, None
    for i in range(len(s) - 1):
        a, b = s[i], s[i + 1]
        dt = b["t"] - a["t"]
        if dt <= 0 or dt > MAX_DT:
            continue
        r = a["robot_pos"]; rv = a["robot_vel"]
        for name, h in a["human_states"].items():
            hp, hv = h["pos"], h["vel"]
            dx, dy = r[0] - hp[0], r[1] - hp[1]
            d = math.hypot(dx, dy)
            for k, thr in DIST_PROFILES.items():
                if d < thr:
                    out[k] += dt
            if d >= D_ACTIVE:
                continue
            # closing speed of robot toward human
            ux, uy = -dx / d, -dy / d
            v_close = max(0.0, rv[0] * ux + rv[1] * uy)
            max_v = max(max_v, v_close)
            for k, thr in SPEED_THRESH.items():
                if v_close > thr:
                    speed_time[k] += dt
            # bearing of robot in the human's motion frame
            hs = math.hypot(hv[0], hv[1])
            if hs < MIN_HUMAN_SPEED:
                sector_time["undefined"] += dt
                bearing = None
            else:
                ang = math.atan2(dy, dx) - math.atan2(hv[1], hv[0])
                bearing = abs((ang + math.pi) % (2 * math.pi) - math.pi)
                deg = math.degrees(bearing)
                if deg <= 30:
                    sector_time["frontal"] += dt
                elif deg <= 90:
                    sector_time["oblique"] += dt
                else:
                    sector_time["side_rear"] += dt
            if d < min_d:
                min_d = d
                bearing_at_min = None if bearing is None else math.degrees(bearing)
    return {
        "run_id": traj["run_id"], "scenario": traj["scenario"],
        "min_dist": round(min_d, 3),
        "max_closing_speed": round(max_v, 3),
        "violation_time_s": {k: round(v, 2) for k, v in out.items()},
        "speed_violation_time_s": {k: round(v, 2) for k, v in speed_time.items()},
        "interaction_sector_time_s": {k: round(v, 2) for k, v in sector_time.items()},
        "bearing_at_min_dist_deg": None if bearing_at_min is None else round(bearing_at_min, 1),
    }


def main():
    files = sorted(glob.glob(os.path.join(RES, "trajectory_*_robot_present_*_j*.json")))
    rows = [analyse(load(f)) for f in files]
    with open(os.path.join(RES, "literature_rescore.json"), "w") as f:
        json.dump({"profiles_m": DIST_PROFILES, "speed_thresholds_mps": SPEED_THRESH, "episodes": rows}, f, indent=1)
    with open(os.path.join(RES, "literature_rescore.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run_id", "min_dist", "max_closing_speed"] + [f"t<{k}" for k in DIST_PROFILES]
                   + ["t_frontal", "t_oblique", "t_side_rear", "t_undef", "bearing_at_min"])
        for r in rows:
            w.writerow([r["run_id"], r["min_dist"], r["max_closing_speed"]]
                       + [r["violation_time_s"][k] for k in DIST_PROFILES]
                       + [r["interaction_sector_time_s"][k] for k in ("frontal", "oblique", "side_rear", "undefined")]
                       + [r["bearing_at_min_dist_deg"]])
    for r in rows:
        print(r["run_id"], r["min_dist"], r["max_closing_speed"], r["violation_time_s"],
              r["speed_violation_time_s"], r["interaction_sector_time_s"], r["bearing_at_min_dist_deg"])
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 2.8))
        names = list(DIST_PROFILES)
        w = 0.08
        for j, r in enumerate(rows):
            xs = [i + (j - len(rows) / 2) * w for i in range(len(names))]
            ax.bar(xs, [r["violation_time_s"][k] for k in names], w,
                   color=("tab:blue" if r["scenario"] == "corridor" else "tab:orange"))
        ax.set_xticks(range(len(names)))
        ax.set_xticklabels([f"{k}\n(d*={DIST_PROFILES[k]:.2f} m)" for k in names])
        ax.set_ylabel("Time inside d* (s)")
        ax.set_title("Same trajectories, literature-derived thresholds (blue: corridor, orange: doorway)")
        fig.tight_layout()
        fig.savefig(os.path.join(RES, "figure_literature_rescore.png"), dpi=200)
    except ImportError:
        print("matplotlib not available: figure skipped")


if __name__ == "__main__":
    main()
