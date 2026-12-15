"""
Online Non-Circular Encounter Segmentation & Observable Reaction Logger (L0 -> L1 record).

Crucial research-integrity property (Zero Circularity):
- This module runs on the ROBOT side. It has ZERO access to HiddenResidentProfile,
  latent thresholds U, or /hunav_reaction_overrides.
- It detects whether a human reacted (`observed_reaction`) purely from observable
  trajectory perturbations relative to the human's pre-encounter baseline motion:
    1. Lateral trajectory deflection >= lat_dev_thresh_m (default 0.18 m) from entry line, OR
    2. Sustained heading deflection >= ang_dev_thresh_deg (16 deg) for >= 0.4 s, OR
    3. Abrupt hesitation/slowdown (speed <= 0.68 * pre-encounter speed for >= 0.4 s while d < 2.5 m).
- Also flags constrained bottleneck geometry (`is_constrained = True`) automatically
  when the close encounter occurs inside narrow doorways so constrained squeezes do not
  corrupt open-space preference estimates.
"""

from dataclasses import dataclass, field, asdict
import math
from typing import Dict, List, Optional, Tuple, Any

from comfort_signals.signals import (
    compute_distance,
    compute_approach_speed,
    compute_approach_bearing,
    check_contact,
    wrap_to_pi,
)
from .identity_channel import IdentityObservation


@dataclass(frozen=True)
class BottleneckZone:
    name: str
    center: Tuple[float, float]
    radius_m: float = 1.35


DEFAULT_BOTTLENECKS: Tuple[BottleneckZone, ...] = (
    # All 8 resident room doorways along y = +2.0 and y = -2.0 in proxy_map
    BottleneckZone("door_top_1", (-9.0, 2.0), 1.25),
    BottleneckZone("door_top_2", (-3.0, 2.0), 1.20),
    BottleneckZone("door_top_3", (3.0, 2.0), 1.20),
    BottleneckZone("door_top_4", (9.0, 2.0), 1.20),
    BottleneckZone("door_bot_1", (-9.0, -2.0), 1.20),
    BottleneckZone("door_bot_2", (-3.0, -2.0), 1.20),
    BottleneckZone("door_bot_3_narrow", (3.0, -2.0), 1.35),  # 1.0 m critical bottleneck
    BottleneckZone("door_bot_4", (9.0, -2.0), 1.20),
)


@dataclass(frozen=True)
class EncounterLoggerConfig:
    d_enter_m: float = 3.00             # Open encounter when d < 3.00 m
    d_exit_m: float = 3.30              # Close encounter when d > 3.30 m (hysteresis)
    d_pre_baseline_max_m: float = 5.50  # Pre-encounter baseline estimation zone [3.0, 5.5] m
    min_encounter_duration_s: float = 0.30
    min_valid_entry_speed_mps: float = 0.12
    lat_dev_thresh_m: float = 0.18      # Observable lateral step-aside threshold (m)
    ang_dev_thresh_deg: float = 16.0    # Observable heading swerve threshold (deg)
    ang_dev_hold_s: float = 0.40        # Minimum swerve duration (s)
    hesitation_speed_ratio: float = 0.68 # Speed drop ratio relative to pre-encounter walking speed
    hesitation_hold_s: float = 0.40     # Minimum slowdown duration while d < 2.5 m (s)
    hesitation_max_dist_m: float = 2.50


@dataclass
class EncounterRecord:
    encounter_id: str
    agent_name: str               # Audit reference only
    observed_user_id: str         # Noisy wristband ID ("res_..." or "unknown")
    id_confidence: float
    id_reliable: bool
    context_tag: str              # e.g. "corridor", "doorway", "common_area"
    is_constrained: bool          # True if encounter occurred in a doorway bottleneck
    bottleneck_name: str
    t_start: float
    t_end: float
    duration_s: float
    d_min_m: float
    v_close_max_mps: float
    contact_occurred: bool
    frontal_time_s: float
    oblique_time_s: float
    rear_time_s: float
    bearing_at_min_deg: float
    entry_human_speed_mps: float
    max_online_lat_dev_m: float
    max_online_ang_dev_deg: float
    min_speed_ratio: float
    observed_reaction: bool
    reaction_cues: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class _ActiveBuffer:
    encounter_id: str
    agent_name: str
    observed_user_id: str
    id_confidence: float
    id_reliable: bool
    t_start: float
    t_last: float
    ref_pos: Tuple[float, float]
    ref_heading: float
    ref_speed: float
    has_moving_ref: bool
    d_min: float = float("inf")
    min_dist_human_pos: Tuple[float, float] = (0.0, 0.0)
    min_dist_robot_pos: Tuple[float, float] = (0.0, 0.0)
    v_close_max: float = 0.0
    contact_occurred: bool = False
    frontal_time: float = 0.0
    oblique_time: float = 0.0
    rear_time: float = 0.0
    bearing_at_min_deg: float = 0.0
    max_lat_dev: float = 0.0
    max_ang_dev_deg: float = 0.0
    ang_violation_time: float = 0.0
    hesitation_time: float = 0.0
    min_speed_ratio: float = 1.0


class OnlineEncounterLogger:
    """
    Real-time L0 working memory encounter segmenter and non-circular reaction detector.
    """

    def __init__(
        self,
        config: Optional[EncounterLoggerConfig] = None,
        bottlenecks: Tuple[BottleneckZone, ...] = DEFAULT_BOTTLENECKS,
        default_context: str = "corridor",
    ):
        self.cfg = config or EncounterLoggerConfig()
        self.bottlenecks = bottlenecks
        self.default_context = default_context
        self.reset()

    def reset(self) -> None:
        self._pre_samples: Dict[str, List[Tuple[float, Tuple[float, float], float, float]]] = {}
        self._active: Dict[str, _ActiveBuffer] = {}
        self._prev_t: Optional[float] = None
        self._counter: int = 0
        self.completed_encounters: List[EncounterRecord] = []

    def classify_geometry(
        self,
        human_pos: Tuple[float, float],
        robot_pos: Tuple[float, float],
    ) -> Tuple[bool, str, str]:
        """
        Determines whether the close encounter lies inside a doorway bottleneck
        or in the open common lounge vs central corridor.
        """
        mid_x = 0.5 * (human_pos[0] + robot_pos[0])
        mid_y = 0.5 * (human_pos[1] + robot_pos[1])

        for bz in self.bottlenecks:
            if (
                compute_distance(human_pos, bz.center) <= bz.radius_m
                or compute_distance(robot_pos, bz.center) <= bz.radius_m
                or math.hypot(mid_x - bz.center[0], mid_y - bz.center[1]) <= bz.radius_m
            ):
                return (True, bz.name, "doorway")

        if mid_x >= 12.0:
            return (False, "", "common_area")
        if abs(mid_y) <= 2.0 and -12.0 <= mid_x < 12.0:
            return (False, "", "corridor")
        return (False, "", self.default_context)

    def step(
        self,
        t_sim: float,
        robot_pos: Tuple[float, float],
        robot_vel: Tuple[float, float],
        human_states: Dict[str, Dict[str, Any]],
        id_observations: Optional[Dict[str, IdentityObservation]] = None,
    ) -> List[EncounterRecord]:
        """
        Processes one 10 Hz observation tick and returns any newly completed EncounterRecords.
        """
        dt = 0.1 if self._prev_t is None else max(0.0, min(0.5, t_sim - self._prev_t))
        self._prev_t = t_sim
        newly_closed: List[EncounterRecord] = []

        for agent_name, h in human_states.items():
            h_pos: Tuple[float, float] = tuple(h["pos"])
            h_vel: Tuple[float, float] = tuple(h.get("vel", (0.0, 0.0)))
            spd = math.hypot(h_vel[0], h_vel[1])
            heading = math.atan2(h_vel[1], h_vel[0]) if spd > 0.06 else float(h.get("heading", 0.0))

            dist = compute_distance(robot_pos, h_pos)
            id_obs = (id_observations or {}).get(agent_name)

            # 1. Maintain pre-encounter motion baseline while approaching in [d_enter, d_pre_baseline_max]
            if self.cfg.d_enter_m <= dist <= self.cfg.d_pre_baseline_max_m and agent_name not in self._active:
                buf = self._pre_samples.setdefault(agent_name, [])
                buf.append((t_sim, h_pos, spd, heading))
                if len(buf) > 15:
                    buf.pop(0)

            # 2. Open encounter when entering d < d_enter_m
            if agent_name not in self._active and dist < self.cfg.d_enter_m:
                self._counter += 1
                enc_id = f"enc_{self._counter:04d}"
                ref_pos, ref_heading, ref_speed, has_ref = self._estimate_entry_baseline(
                    agent_name, h_pos, spd, heading
                )
                obs_uid = id_obs.observed_id if id_obs is not None else agent_name
                obs_conf = id_obs.confidence if id_obs is not None else 1.0
                obs_rel = id_obs.is_reliable if id_obs is not None else True

                self._active[agent_name] = _ActiveBuffer(
                    encounter_id=enc_id,
                    agent_name=agent_name,
                    observed_user_id=obs_uid,
                    id_confidence=obs_conf,
                    id_reliable=obs_rel,
                    t_start=t_sim,
                    t_last=t_sim,
                    ref_pos=ref_pos,
                    ref_heading=ref_heading,
                    ref_speed=ref_speed,
                    has_moving_ref=has_ref,
                    min_dist_human_pos=h_pos,
                    min_dist_robot_pos=robot_pos,
                )

            # 3. Update active encounter buffer
            if agent_name in self._active:
                ab = self._active[agent_name]
                ab.t_last = t_sim

                # Upgrade ID observation if tag came into reliable range during encounter
                if id_obs is not None and id_obs.confidence > ab.id_confidence:
                    ab.observed_user_id = id_obs.observed_id
                    ab.id_confidence = id_obs.confidence
                    ab.id_reliable = id_obs.is_reliable

                # Late baseline capture if human only started moving right at encounter entry
                if not ab.has_moving_ref and spd >= self.cfg.min_valid_entry_speed_mps and dist > 2.2:
                    ab.ref_pos = h_pos
                    ab.ref_heading = heading
                    ab.ref_speed = spd
                    ab.has_moving_ref = True

                v_close = compute_approach_speed(robot_pos, robot_vel, h_pos, d_active=self.cfg.d_exit_m)
                bearing_deg, sector = compute_approach_bearing(robot_pos, h_pos, heading)

                if dist < ab.d_min:
                    ab.d_min = dist
                    ab.bearing_at_min_deg = bearing_deg
                    ab.min_dist_human_pos = h_pos
                    ab.min_dist_robot_pos = robot_pos

                if v_close > ab.v_close_max:
                    ab.v_close_max = v_close

                if check_contact(dist):
                    ab.contact_occurred = True

                if sector == "frontal":
                    ab.frontal_time += dt
                elif sector == "oblique":
                    ab.oblique_time += dt
                else:
                    ab.rear_time += dt

                # Online trajectory perturbation relative to pre-encounter ray
                if ab.has_moving_ref:
                    # Exclude goal-arrival slowdown near corridor/room endpoints
                    near_corridor_end = abs(h_pos[0]) > 8.2 and abs(h_pos[1]) < 1.8
                    if not near_corridor_end:
                        dx_line = h_pos[0] - ab.ref_pos[0]
                        dy_line = h_pos[1] - ab.ref_pos[1]
                        ux_ref = math.cos(ab.ref_heading)
                        uy_ref = math.sin(ab.ref_heading)
                        # Perpendicular distance from pre-encounter line of travel
                        lat_dev = abs(-dx_line * uy_ref + dy_line * ux_ref)
                        if lat_dev > ab.max_lat_dev:
                            ab.max_lat_dev = lat_dev

                        if spd > 0.08:
                            ang_dev = abs(math.degrees(wrap_to_pi(heading - ab.ref_heading)))
                            if ang_dev > ab.max_ang_dev_deg:
                                ab.max_ang_dev_deg = ang_dev
                            if ang_dev >= self.cfg.ang_dev_thresh_deg:
                                ab.ang_violation_time += dt

                        if dist <= self.cfg.hesitation_max_dist_m and ab.ref_speed >= self.cfg.min_valid_entry_speed_mps:
                            ratio = spd / ab.ref_speed
                            if ratio < ab.min_speed_ratio:
                                ab.min_speed_ratio = ratio
                            if ratio <= self.cfg.hesitation_speed_ratio:
                                ab.hesitation_time += dt

                # 4. Close encounter when human exits hysteresis radius
                if dist > self.cfg.d_exit_m:
                    rec = self._finalize_buffer(ab)
                    if rec is not None:
                        self.completed_encounters.append(rec)
                        newly_closed.append(rec)
                    del self._active[agent_name]
                    self._pre_samples.pop(agent_name, None)

        return newly_closed

    def flush_all(self) -> List[EncounterRecord]:
        """Flushes any still-open encounters at episode termination."""
        flushed: List[EncounterRecord] = []
        for agent_name in list(self._active.keys()):
            rec = self._finalize_buffer(self._active.pop(agent_name))
            if rec is not None:
                self.completed_encounters.append(rec)
                flushed.append(rec)
        return flushed

    def _estimate_entry_baseline(
        self,
        agent_name: str,
        curr_pos: Tuple[float, float],
        curr_spd: float,
        curr_heading: float,
    ) -> Tuple[Tuple[float, float], float, float, bool]:
        hist = self._pre_samples.get(agent_name, [])
        moving = [item for item in hist if item[2] >= self.cfg.min_valid_entry_speed_mps]
        if moving:
            ref_pos = moving[0][1]
            mean_spd = sum(x[2] for x in moving) / len(moving)
            sin_s = sum(math.sin(x[3]) for x in moving)
            cos_s = sum(math.cos(x[3]) for x in moving)
            mean_hdg = math.atan2(sin_s, cos_s)
            return (ref_pos, mean_hdg, mean_spd, True)
        if curr_spd >= self.cfg.min_valid_entry_speed_mps:
            return (curr_pos, curr_heading, curr_spd, True)
        return (curr_pos, curr_heading, curr_spd, False)

    def _finalize_buffer(self, ab: _ActiveBuffer) -> Optional[EncounterRecord]:
        duration = max(0.0, ab.t_last - ab.t_start)
        if duration < self.cfg.min_encounter_duration_s:
            return None

        is_constr, b_name, ctx = self.classify_geometry(ab.min_dist_human_pos, ab.min_dist_robot_pos)

        cues: List[str] = []
        if ab.contact_occurred:
            cues.append("physical_contact")
        if ab.max_lat_dev >= self.cfg.lat_dev_thresh_m:
            cues.append("lateral_sidestep")
        if ab.ang_violation_time >= self.cfg.ang_dev_hold_s:
            cues.append("heading_swerve")
        if ab.hesitation_time >= self.cfg.hesitation_hold_s:
            cues.append("speed_hesitation")

        return EncounterRecord(
            encounter_id=ab.encounter_id,
            agent_name=ab.agent_name,
            observed_user_id=ab.observed_user_id,
            id_confidence=round(ab.id_confidence, 4),
            id_reliable=ab.id_reliable,
            context_tag=ctx,
            is_constrained=is_constr,
            bottleneck_name=b_name,
            t_start=round(ab.t_start, 3),
            t_end=round(ab.t_last, 3),
            duration_s=round(duration, 3),
            d_min_m=round(ab.d_min, 4),
            v_close_max_mps=round(ab.v_close_max, 4),
            contact_occurred=ab.contact_occurred,
            frontal_time_s=round(ab.frontal_time, 3),
            oblique_time_s=round(ab.oblique_time, 3),
            rear_time_s=round(ab.rear_time, 3),
            bearing_at_min_deg=round(ab.bearing_at_min_deg, 2),
            entry_human_speed_mps=round(ab.ref_speed, 4),
            max_online_lat_dev_m=round(ab.max_lat_dev, 4),
            max_online_ang_dev_deg=round(ab.max_ang_dev_deg, 2),
            min_speed_ratio=round(ab.min_speed_ratio, 4),
            observed_reaction=(len(cues) > 0),
            reaction_cues=cues,
        )
