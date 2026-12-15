"""
Preference-driven human reaction model (fixes Review Issue S1).

Important architectural separation (Zero Circularity):
- This module belongs strictly to the SIMULATED ENVIRONMENT (ground-truth human simulator),
  NEVER to the robot's perception or memory updater.
- Each simulated resident u holds a hidden preference tuple (d_star, v_star) grounded in
  published user studies (Sorokowska et al. 2017; Hall 1966; Butler & Agah 2001).
- During an encounter (d < d_active), discomfort exceedance z(t) drives a monotone latent-utility
  logistic trigger U_{u,e} ~ Uniform(0, 1), ensuring an exact per-encounter reaction probability:
      P(react | z_peak) = sigmoid(beta_0 + beta_1 * z_peak)
  invariant to simulation tick rate (10 Hz, 20 Hz, or 2D surrogate), with background false-positive
  rate p_0 = sigmoid(beta_0) ~ 0.10 when z_peak = 0.
"""

from dataclasses import dataclass
import math
import random
from typing import Dict, Optional, Tuple

from comfort_signals.profiles import LITERATURE_PROFILES
from comfort_signals.signals import compute_distance, compute_approach_speed


@dataclass(frozen=True)
class HiddenResidentProfile:
    resident_id: str          # Persistent resident identity (e.g. "res_close", "res_stranger")
    agent_name: str           # Simulator entity name (e.g. "agent1")
    d_star: float             # Hidden preferred center-to-center distance (m)
    v_star: float             # Hidden max comfortable closing speed (m/s)
    profile_key: str = "custom"
    fragile: bool = False     # If True, flagged sensitive in care-home roster


def make_profile_from_literature(
    resident_id: str,
    agent_name: str,
    profile_key: str,
    d_offset: float = 0.0,
    v_offset: float = 0.0,
) -> HiddenResidentProfile:
    """Constructs a hidden resident profile from LITERATURE_PROFILES with optional individual offset."""
    key = profile_key.strip().lower()
    if key not in LITERATURE_PROFILES:
        raise ValueError(f"Unknown literature profile '{profile_key}'. Expected one of {list(LITERATURE_PROFILES)}")
    base = LITERATURE_PROFILES[key]
    return HiddenResidentProfile(
        resident_id=resident_id,
        agent_name=agent_name,
        d_star=max(0.65, round(base.d_pref + d_offset, 4)),
        v_star=max(0.15, round(base.v_max_approach + v_offset, 4)),
        profile_key=key,
        fragile=(key == "lit_stranger"),
    )


@dataclass(frozen=True)
class LogisticReactionConfig:
    d_active: float = 3.0            # Active interaction zone entry radius (m)
    d_reset: float = 3.30            # Hysteresis exit radius to reset for next encounter (m)
    sigma_d: float = 0.10            # Distance exceedance scale (m)
    sigma_v: float = 0.06            # Closing-speed exceedance scale (m/s)
    beta_0: float = -2.20            # Log-odds at zero violation -> p_0 = sigmoid(-2.20) = 0.0998 (~10%)
    beta_1: float = 2.20             # Slope wrt dimensionless exceedance z
    reaction_duration_s: float = 2.4 # Duration of physical sidestep/hesitation pulse (s)
    reaction_force_scale: float = 5.0
    reaction_speed_scale: float = 0.50


class LogisticReactionModel:
    """Stateless mathematical reaction probability model."""

    def __init__(self, config: Optional[LogisticReactionConfig] = None):
        self.cfg = config or LogisticReactionConfig()

    @staticmethod
    def sigmoid(x: float) -> float:
        if x >= 0.0:
            z = math.exp(-x)
            return 1.0 / (1.0 + z)
        z = math.exp(x)
        return z / (1.0 + z)

    def compute_exceedance(
        self,
        distance_m: float,
        closing_speed_mps: float,
        profile: HiddenResidentProfile,
    ) -> float:
        """
        Computes dimensionless discomfort exceedance z >= 0.
        Returns 0.0 outside d_active or when both d >= d_star and v_close <= v_star.
        """
        if distance_m >= self.cfg.d_active:
            return 0.0
        delta_d = max(0.0, profile.d_star - distance_m)
        delta_v = max(0.0, closing_speed_mps - profile.v_star)
        return (delta_d / self.cfg.sigma_d) + (delta_v / self.cfg.sigma_v)

    def reaction_probability(self, z_exceedance: float) -> float:
        """Exact encounter reaction probability P(react | z) = sigmoid(beta_0 + beta_1 * z)."""
        z = max(0.0, float(z_exceedance))
        return self.sigmoid(self.cfg.beta_0 + self.cfg.beta_1 * z)

    def encounter_reaction_prob_for_kinematics(
        self,
        min_distance_m: float,
        max_closing_speed_mps: float,
        profile: HiddenResidentProfile,
    ) -> float:
        z = self.compute_exceedance(min_distance_m, max_closing_speed_mps, profile)
        return self.reaction_probability(z)


class ResidentReactionTracker:
    """
    Causal, tick-rate-invariant per-resident encounter reaction state machine.
    Uses a single latent threshold U ~ Uniform(0, 1) per encounter so that
    P(triggers at some t in encounter) == sigmoid(beta_0 + beta_1 * max_t z(t)).
    """

    def __init__(
        self,
        profiles: Dict[str, HiddenResidentProfile],
        seed: int = 42,
        config: Optional[LogisticReactionConfig] = None,
    ):
        self.profiles = dict(profiles)  # agent_name -> HiddenResidentProfile
        self.model = LogisticReactionModel(config)
        self.cfg = self.model.cfg
        self.rng = random.Random(int(seed))

        self._in_encounter: Dict[str, bool] = {}
        self._latent_u: Dict[str, float] = {}
        self._z_peak: Dict[str, float] = {}
        self._triggered_this_encounter: Dict[str, bool] = {}
        self._active_until_t: Dict[str, float] = {}
        self._lateral_sign: Dict[str, float] = {}
        self.encounter_history: list = []

    def reset(self, seed: Optional[int] = None) -> None:
        if seed is not None:
            self.rng = random.Random(int(seed))
        self._in_encounter.clear()
        self._latent_u.clear()
        self._z_peak.clear()
        self._triggered_this_encounter.clear()
        self._active_until_t.clear()
        self._lateral_sign.clear()
        self.encounter_history.clear()

    def step(
        self,
        t_sim: float,
        robot_pos: Tuple[float, float],
        robot_vel: Tuple[float, float],
        human_states: Dict[str, Dict[str, Tuple[float, float]]],
    ) -> Dict[str, Dict[str, float]]:
        """
        Updates reaction states at simulation time t_sim.
        Returns a dict {agent_name: {'active': bool, 'force_scale': float, 'speed_scale': float,
                                     'lateral_sign': float, 'p_react': float, 'z_peak': float}}
        suitable for driving HuNavSim (/hunav_reaction_overrides) or the 2D surrogate.
        """
        overrides: Dict[str, Dict[str, float]] = {}

        for agent_name, h_state in human_states.items():
            prof = self.profiles.get(agent_name)
            if prof is None:
                continue

            h_pos = h_state["pos"]
            h_vel = h_state.get("vel", (0.0, 0.0))
            h_yaw = float(h_state.get("heading", math.atan2(h_vel[1], h_vel[0]) if hypot2(h_vel) > 0.05 else 0.0))

            dist = compute_distance(robot_pos, h_pos)
            v_close = compute_approach_speed(robot_pos, robot_vel, h_pos, d_active=self.cfg.d_active)

            in_enc = self._in_encounter.get(agent_name, False)
            if not in_enc and dist < self.cfg.d_active:
                # Enter new encounter: draw single latent threshold U ~ Uniform(0, 1)
                in_enc = True
                self._in_encounter[agent_name] = True
                self._latent_u[agent_name] = self.rng.random()
                self._z_peak[agent_name] = 0.0
                self._triggered_this_encounter[agent_name] = False

                # Choose lateral step-aside direction in human's left-normal frame away from robot
                ln_x, ln_y = -math.sin(h_yaw), math.cos(h_yaw)
                away_x, away_y = h_pos[0] - robot_pos[0], h_pos[1] - robot_pos[1]
                dot_side = away_x * ln_x + away_y * ln_y
                # Also avoid stepping directly into corridor walls (|y| > 1.35m)
                if abs(h_pos[1]) > 1.10:
                    lat_sign = -1.0 if (h_pos[1] * ln_y) > 0 else 1.0
                else:
                    lat_sign = 1.0 if dot_side >= 0.0 else -1.0
                self._lateral_sign[agent_name] = lat_sign

            elif in_enc and dist > self.cfg.d_reset:
                self.encounter_history.append({
                    "agent_name": agent_name,
                    "resident_id": prof.resident_id,
                    "profile_key": prof.profile_key,
                    "t_end": t_sim,
                    "z_peak": round(self._z_peak.get(agent_name, 0.0), 4),
                    "p_peak": round(self.model.reaction_probability(self._z_peak.get(agent_name, 0.0)), 4),
                    "latent_u": round(self._latent_u.get(agent_name, 0.5), 4),
                    "ground_truth_reacted": bool(self._triggered_this_encounter.get(agent_name, False)),
                })
                in_enc = False
                self._in_encounter[agent_name] = False

            z_now = self.model.compute_exceedance(dist, v_close, prof) if in_enc else 0.0
            if in_enc:
                z_pk = max(self._z_peak.get(agent_name, 0.0), z_now)
                self._z_peak[agent_name] = z_pk
                p_now = self.model.reaction_probability(z_pk)

                # Spontaneous noise reacts once robot enters visible proximity (< 2.2m),
                # while violation-driven reaction fires immediately at threshold crossing.
                can_fire = (z_pk > 0.0) or (dist < 2.20)
                if can_fire and not self._triggered_this_encounter[agent_name]:
                    if p_now >= self._latent_u[agent_name]:
                        self._triggered_this_encounter[agent_name] = True
                        self._active_until_t[agent_name] = t_sim + self.cfg.reaction_duration_s
            else:
                z_pk = 0.0
                p_now = self.model.reaction_probability(0.0)

            is_active = t_sim < self._active_until_t.get(agent_name, -1.0)
            overrides[agent_name] = {
                "active": is_active,
                "triggered_in_encounter": bool(self._triggered_this_encounter.get(agent_name, False)),
                "force_scale": self.cfg.reaction_force_scale if is_active else 0.0,
                "speed_scale": self.cfg.reaction_speed_scale if is_active else 1.0,
                "lateral_sign": self._lateral_sign.get(agent_name, 1.0),
                "p_react": p_now,
                "z_peak": z_pk,
            }

        return overrides


def hypot2(v: Tuple[float, float]) -> float:
    return math.hypot(v[0], v[1])
