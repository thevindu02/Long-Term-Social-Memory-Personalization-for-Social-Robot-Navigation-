"""
BLE / RFID Wearable Wristband Identity Channel (addresses Examiner KTK's interim question).

Models a realistic elder-care wearable wristband identification reader on the robot:
- Range-gated RSSI detection (beyond max_range_m -> unknown, confidence 0.0)
- Packet dropout probability p_drop -> observed_id = "unknown"
- Misidentification (tag confusion) probability p_misid -> swaps true resident_id with
  another enrolled resident in the facility roster
- Conservative safety fallback: whenever observed_id == "unknown" or confidence < threshold,
  the navigation actuator falls back to the conservative Stranger prior (d_hat=1.35m, v_hat=0.25m/s)
  and flags id_reliable=False so noisy encounters do not corrupt another resident's memory.
"""

from dataclasses import dataclass
import math
import random
from typing import Dict, List, Optional, Tuple

from comfort_signals.profiles import LITERATURE_PROFILES


@dataclass(frozen=True)
class WristbandChannelConfig:
    max_range_m: float = 4.5          # Maximum reliable BLE/RFID read range (m)
    dropout_prob: float = 0.05        # Encounter-level tag dropout rate
    misid_prob: float = 0.05          # Encounter-level tag confusion rate among roster
    confidence_threshold: float = 0.60
    fallback_d_hat: float = LITERATURE_PROFILES["lit_stranger"].d_pref          # 1.35 m
    fallback_v_hat: float = LITERATURE_PROFILES["lit_stranger"].v_max_approach  # 0.25 m/s


@dataclass(frozen=True)
class IdentityObservation:
    agent_name: str
    observed_id: str      # Enrolled resident_id or "unknown"
    confidence: float     # Reader confidence in [0.0, 1.0]
    is_reliable: bool     # True iff observed_id != "unknown" and confidence >= threshold
    outcome_type: str     # Audit tag: "correct" | "misidentified" | "dropout" | "out_of_range"


class WristbandIdentityChannel:
    """
    Simulates encounter-consistent BLE/RFID wristband identification with noise and fallback.
    """

    def __init__(
        self,
        agent_to_resident: Dict[str, str],
        roster_ids: Optional[List[str]] = None,
        seed: int = 42,
        config: Optional[WristbandChannelConfig] = None,
    ):
        self.agent_to_resident = dict(agent_to_resident)
        all_ids = sorted(set(roster_ids or []) | set(agent_to_resident.values()))
        # Ensure at least 2 distinct IDs exist in roster so misidentification is always meaningful
        if len(all_ids) < 2:
            all_ids = sorted(set(all_ids) | {"res_decoy_A", "res_decoy_B"})
        self.roster_ids: List[str] = all_ids
        self.cfg = config or WristbandChannelConfig()
        self.rng = random.Random(int(seed))

        # Latched encounter-level tag read per agent (resets when distance > max_range_m + 0.3m)
        self._latched_reads: Dict[str, Tuple[str, str, float]] = {}

    def reset(self, seed: Optional[int] = None) -> None:
        if seed is not None:
            self.rng = random.Random(int(seed))
        self._latched_reads.clear()

    def observe(
        self,
        agent_name: str,
        distance_m: float,
    ) -> IdentityObservation:
        """
        Produces a realistic wristband observation for `agent_name` at `distance_m`.
        """
        if distance_m > self.cfg.max_range_m:
            if distance_m > self.cfg.max_range_m + 0.30:
                self._latched_reads.pop(agent_name, None)
            return IdentityObservation(
                agent_name=agent_name,
                observed_id="unknown",
                confidence=0.0,
                is_reliable=False,
                outcome_type="out_of_range",
            )

        true_id = self.agent_to_resident.get(agent_name, "unknown")
        if true_id == "unknown":
            return IdentityObservation(
                agent_name=agent_name,
                observed_id="unknown",
                confidence=0.0,
                is_reliable=False,
                outcome_type="dropout",
            )

        if agent_name not in self._latched_reads:
            u = self.rng.random()
            if u < self.cfg.dropout_prob:
                obs_id = "unknown"
                outcome = "dropout"
                base_conf = 0.0
            elif u < (self.cfg.dropout_prob + self.cfg.misid_prob):
                candidates = [rid for rid in self.roster_ids if rid != true_id]
                obs_id = self.rng.choice(candidates)
                outcome = "misidentified"
                # Multipath / cross-read typically yields moderate-to-high RSSI confidence
                base_conf = self.rng.uniform(0.55, 0.85)
            else:
                obs_id = true_id
                outcome = "correct"
                base_conf = self.rng.uniform(0.82, 0.99)
            self._latched_reads[agent_name] = (obs_id, outcome, base_conf)

        obs_id, outcome, base_conf = self._latched_reads[agent_name]
        if obs_id == "unknown":
            conf = 0.0
        else:
            # Gentle RSSI attenuation near max_range_m
            range_factor = max(0.65, 1.0 - 0.25 * (distance_m / max(1e-3, self.cfg.max_range_m)) ** 2)
            conf = round(min(1.0, base_conf * range_factor), 4)

        reliable = (obs_id != "unknown") and (conf >= self.cfg.confidence_threshold)
        return IdentityObservation(
            agent_name=agent_name,
            observed_id=obs_id if reliable else ("unknown" if obs_id == "unknown" else obs_id),
            confidence=conf,
            is_reliable=reliable,
            outcome_type=outcome,
        )

    def resolve_navigation_target(
        self,
        obs: IdentityObservation,
        memory_lookup: Dict[str, Tuple[float, float]],
    ) -> Tuple[float, float, bool]:
        """
        Resolves (d_hat, v_hat, used_fallback) for the actuator.
        Falls back to conservative Stranger limits whenever ID is unknown, low-confidence,
        or absent from memory.
        """
        if not obs.is_reliable or obs.observed_id not in memory_lookup:
            return (self.cfg.fallback_d_hat, self.cfg.fallback_v_hat, True)
        d_hat, v_hat = memory_lookup[obs.observed_id]
        return (float(d_hat), float(v_hat), False)
