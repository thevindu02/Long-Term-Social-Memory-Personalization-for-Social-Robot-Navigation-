"""
Comfort profile specifications for social robot navigation evaluation.
Includes:
1. LITERATURE_PROFILES: empirically grounded distance & approach-speed thresholds from
   published user studies (Sorokowska et al. 2017; Hall 1966; Butler & Agah 2001).
2. PROFILES: legacy Phase-1 profiles (Sensitive, Balanced, Tolerant) retained for
   backward-compatible baseline verification and unit tests.
"""

from dataclasses import dataclass
from typing import Dict


@dataclass(frozen=True)
class ComfortProfile:
    name: str
    d_pref: float                          # Preferred center-to-center proxemic distance (m)
    v_max_approach: float                  # Maximum comfortable robot closing speed (m/s)
    detour_ratio_threshold: float          # Trajectory irregularity: path length increase ratio threshold
    angular_deviation_threshold_deg: float # Trajectory irregularity: angular deviation threshold (deg)
    angular_time_threshold_sec: float      # Trajectory irregularity: time-in-violation threshold (s)
    d_active: float = 3.0                  # Distance gating for active interaction (m)
    robot_radius: float = 0.20             # SDF robot cylinder radius (m)
    human_radius: float = 0.40             # Human collision radius (m)
    contact_distance: float = 0.60         # Physical contact threshold: r_robot + r_human (m)
    min_nominal_path_length: float = 0.20  # Guard against near-zero division for stationary humans (m)
    citation: str = ""                     # Empirical source for threshold values


# Literature-derived profiles (primary research profiles)
LITERATURE_PROFILES: Dict[str, ComfortProfile] = {
    "lit_close": ComfortProfile(
        name="Lit-Close",
        d_pref=0.77,
        v_max_approach=0.38,
        detour_ratio_threshold=0.15,
        angular_deviation_threshold_deg=25.0,
        angular_time_threshold_sec=1.5,
        citation="Sorokowska et al. (2017) low-distance national stranger mean (~0.77m); Butler & Agah (2001) upper comfortable approach speed (0.38 m/s)",
    ),
    "lit_acq": ComfortProfile(
        name="Lit-Acquaintance",
        d_pref=0.92,
        v_max_approach=0.38,
        detour_ratio_threshold=0.10,
        angular_deviation_threshold_deg=20.0,
        angular_time_threshold_sec=1.5,
        citation="Sorokowska et al. (2017) 42-country global acquaintance mean (0.92m, habituated robot); Butler & Agah (2001) upper comfortable speed (0.38 m/s)",
    ),
    "lit_hall": ComfortProfile(
        name="Lit-Hall",
        d_pref=1.20,
        v_max_approach=0.25,
        detour_ratio_threshold=0.08,
        angular_deviation_threshold_deg=15.0,
        angular_time_threshold_sec=1.0,
        citation="Hall (1966) personal/social boundary (1.20m); Butler & Agah (2001) lower comfortable approach speed bound (0.25 m/s)",
    ),
    "lit_stranger": ComfortProfile(
        name="Lit-Stranger",
        d_pref=1.35,
        v_max_approach=0.25,
        detour_ratio_threshold=0.05,
        angular_deviation_threshold_deg=15.0,
        angular_time_threshold_sec=1.0,
        citation="Sorokowska et al. (2017) 42-country global stranger mean (1.35m, unfamiliar robot / older adults prior); Butler & Agah (2001) lower comfortable speed (0.25 m/s)",
    ),
}


# Legacy Phase-1 profiles kept for backward compatibility
PROFILES: Dict[str, ComfortProfile] = {
    "sensitive": ComfortProfile(
        name="Sensitive",
        d_pref=1.20,
        v_max_approach=0.10,
        detour_ratio_threshold=0.05,
        angular_deviation_threshold_deg=15.0,
        angular_time_threshold_sec=1.0,
        citation="Phase-1 heuristic baseline",
    ),
    "balanced": ComfortProfile(
        name="Balanced",
        d_pref=0.90,
        v_max_approach=0.16,
        detour_ratio_threshold=0.10,
        angular_deviation_threshold_deg=20.0,
        angular_time_threshold_sec=1.5,
        citation="Phase-1 heuristic baseline",
    ),
    "tolerant": ComfortProfile(
        name="Tolerant",
        d_pref=0.70,
        v_max_approach=0.22,
        detour_ratio_threshold=0.20,
        angular_deviation_threshold_deg=25.0,
        angular_time_threshold_sec=2.0,
        citation="Phase-1 heuristic baseline",
    ),
}

ALL_PROFILES: Dict[str, ComfortProfile] = {**PROFILES, **LITERATURE_PROFILES}


def get_profile(name: str) -> ComfortProfile:
    key = name.strip().lower()
    if key in ALL_PROFILES:
        return ALL_PROFILES[key]
    raise ValueError(f"Unknown comfort profile '{name}'. Choose from: {list(ALL_PROFILES.keys())}")
