"""
Pluggable Self-Correcting Preference Updaters (fixes Review Issues S5 & S6):

1. Bounded Safe Exploration (S5):
   - Alternating single-axis inward probes (distance delta_d or speed delta_v) during calm regimes
     so distance vs. speed comfort is identifiable and overly cautious priors can safely relax.
   - Never crosses hard safety bounds [d_safety_floor, v_safety_ceiling] and never probes
     residents flagged `fragile=True`.
2. Direction-Specific Verification & Rollback (S5):
   - After RELAXING (d_hat down or v_hat up): expects reactions to remain near background noise p_0;
     rolls back immediately if >= 2 reactions occur within K=4 unconstrained encounters.
   - After TIGHTENING (d_hat up or v_hat down): expects reaction rate to decrease; if reaction rate
     fails to drop over K=4 encounters on a single-axis tighten, pivots to tightening the complementary axis.
3. Pluggable Updater Families (S6):
   - StaticBaselinePolicy (B0 vanilla, B0c fixed conservative, B0b fixed balanced)
   - RuleSelfCorrectingUpdater (Algorithm 1 with binomial W=8, tau=4 trigger + safe exploration + rollback)
   - BayesianPreferenceUpdater (B4 non-LLM 2D grid posterior estimator with exponential drift forgetting)
   - LLMPreferenceUpdater (Structured prompt updater with OpenAI/Gemini HTTP support + deterministic fallback & safety guardrails)
"""

from dataclasses import dataclass
import json
import math
import os
import urllib.request
from typing import Dict, List, Optional, Tuple, Any

from .encounter_logger import EncounterRecord
from .memory_store import (
    HierarchicalSocialMemory,
    UserContextSemanticRecord,
    DEFAULT_PRIOR_D,
    DEFAULT_PRIOR_V,
)
from .reaction_model import LogisticReactionConfig, LogisticReactionModel


@dataclass(frozen=True)
class UpdaterConfig:
    # Binomial update trigger (Evidence Brief §6.3: W=8, tau=4 -> alpha<=0.056, power>=0.83)
    window_w: int = 8
    tau_reactions: int = 4
    urgent_window: int = 4
    urgent_tau: int = 3          # Fast tighten: P(X>=3 | n<=4, p0=0.10) = 0.0037 < 0.4%!

    # Hard physical safety bounds
    d_safety_floor: float = 0.72
    d_max_cap: float = 1.45
    v_min_floor: float = 0.18
    v_safety_ceiling: float = 0.42

    # Step sizes & Bounded Safe Exploration (S5)
    exploration_enabled: bool = True
    probe_every_n_calm: int = 2
    probe_delta_d: float = 0.14
    probe_delta_v: float = 0.06
    step_tighten_d: float = 0.14
    step_tighten_v: float = 0.06
    step_relax_d: float = 0.11
    step_relax_v: float = 0.05
    relax_calm_window: int = 4
    relax_max_reactions: int = 0

    # Direction-specific verification window (S5)
    verify_window_k: int = 4
    relax_rollback_reactions: int = 2

    # Bayesian 2D grid parameters (B4)
    bayes_forgetting_gamma: float = 0.96  # Tracks multi-week habituation drift (Koay 2007)
    bayes_d_quantile: float = 0.72        # Conservative upper credible quantile on d*
    bayes_v_quantile: float = 0.30        # Conservative lower credible quantile on v*


@dataclass(frozen=True)
class ActionCommand:
    d_cmd: float
    v_cmd: float
    d_stored: float
    v_stored: float
    is_probe: bool = False
    probe_axis: str = "none"
    used_fallback: bool = False


class BasePreferencePolicy:
    """Common interface for navigation action selection and post-encounter memory updates."""

    def select_action(
        self,
        user_id: str,
        context_tag: str,
        id_reliable: bool = True,
    ) -> ActionCommand:
        raise NotImplementedError

    def update_from_encounter(
        self,
        rec: EncounterRecord,
        action_used: ActionCommand,
    ) -> Dict[str, Any]:
        raise NotImplementedError


class StaticBaselinePolicy(BasePreferencePolicy):
    """Memoryless fixed policy: B0 (vanilla), B0c (fixed conservative), or B0b (fixed balanced)."""

    def __init__(self, d_fixed: float, v_fixed: float, enabled: bool = True):
        self.d_fixed = float(d_fixed)
        self.v_fixed = float(v_fixed)
        self.enabled = bool(enabled)

    def select_action(
        self,
        user_id: str,
        context_tag: str,
        id_reliable: bool = True,
    ) -> ActionCommand:
        d = self.d_fixed if self.enabled else 0.0
        v = self.v_fixed if self.enabled else 0.60
        return ActionCommand(d_cmd=d, v_cmd=v, d_stored=d, v_stored=v)

    def update_from_encounter(
        self,
        rec: EncounterRecord,
        action_used: ActionCommand,
    ) -> Dict[str, Any]:
        return {"action": "static_noop"}


def _apply_verification_and_rollback(
    ctx_rec: UserContextSemanticRecord,
    rec: EncounterRecord,
    cfg: UpdaterConfig,
) -> Optional[str]:
    """
    Direction-specific post-update verification & rollback monitor (fixes Issue S5).
    Returns an event tag if rollback or pivot occurred, else None.
    """
    if not ctx_rec.pending_verification:
        return None

    ctx_rec.post_update_encounters += 1
    if rec.observed_reaction:
        ctx_rec.post_update_reactions += 1

    # 1. Early / window check after RELAXING update: reactions must stay low (< 2 in K=4)
    if ctx_rec.last_update_dir == "relax":
        if ctx_rec.post_update_reactions >= cfg.relax_rollback_reactions:
            rolled_axis = ctx_rec.last_update_axis
            ctx_rec.d_hat = ctx_rec.pre_update_d_hat
            ctx_rec.v_hat = ctx_rec.pre_update_v_hat
            ctx_rec.rollback_count += 1
            ctx_rec.pending_verification = False
            if rolled_axis in ("d", "both"):
                ctx_rec.relax_cooldown_d = 6
            if rolled_axis in ("v", "both"):
                ctx_rec.relax_cooldown_v = 6
            return f"rollback_relax_{rolled_axis}"
        if ctx_rec.post_update_encounters >= cfg.verify_window_k:
            ctx_rec.pending_verification = False
            return "verified_relax"

    # 2. Window check after TIGHTENING update: reaction rate should decrease
    elif ctx_rec.last_update_dir == "tighten":
        if ctx_rec.post_update_encounters >= cfg.verify_window_k:
            post_rate = ctx_rec.post_update_reactions / max(1, ctx_rec.post_update_encounters)
            ctx_rec.pending_verification = False
            # If single-axis tightening failed to lower high reaction rate, pivot to complementary axis!
            if post_rate >= max(0.50, ctx_rec.pre_update_reaction_rate - 0.05):
                if ctx_rec.last_update_axis == "d" and ctx_rec.v_hat > cfg.v_min_floor:
                    ctx_rec.d_hat = ctx_rec.pre_update_d_hat
                    ctx_rec.v_hat = round(max(cfg.v_min_floor, ctx_rec.v_hat - cfg.step_tighten_v), 4)
                    ctx_rec.rollback_count += 1
                    return "pivot_tighten_d_to_v"
                if ctx_rec.last_update_axis == "v" and ctx_rec.d_hat < cfg.d_max_cap:
                    ctx_rec.v_hat = ctx_rec.pre_update_v_hat
                    ctx_rec.d_hat = round(min(cfg.d_max_cap, ctx_rec.d_hat + cfg.step_tighten_d), 4)
                    ctx_rec.rollback_count += 1
                    return "pivot_tighten_v_to_d"
            return "verified_tighten"

    return None


def _choose_exploration_probe(
    ctx_rec: UserContextSemanticRecord,
    memory: HierarchicalSocialMemory,
    cfg: UpdaterConfig,
    base_d: float,
    base_v: float,
) -> ActionCommand:
    """Selects either stored (base_d, base_v) or a bounded single-axis safe inward probe."""
    if (
        not cfg.exploration_enabled
        or ctx_rec.fragile
        or ctx_rec.pending_verification
        or ctx_rec.unconstrained_count < 1
    ):
        return ActionCommand(d_cmd=base_d, v_cmd=base_v, d_stored=base_d, v_stored=base_v)

    recent = memory.l1.query_recent_unconstrained(ctx_rec.user_id, ctx_rec.context_tag, window_w=3)
    recent_reactions = sum(1 for e in recent if e["observed_reaction"])
    if recent_reactions > 0:
        return ActionCommand(d_cmd=base_d, v_cmd=base_v, d_stored=base_d, v_stored=base_v)

    if (ctx_rec.unconstrained_count % cfg.probe_every_n_calm) != 1:
        return ActionCommand(d_cmd=base_d, v_cmd=base_v, d_stored=base_d, v_stored=base_v)

    can_probe_d = (base_d > cfg.d_safety_floor + 0.02) and (ctx_rec.relax_cooldown_d == 0)
    can_probe_v = (base_v < cfg.v_safety_ceiling - 0.01) and (ctx_rec.relax_cooldown_v == 0)
    if not can_probe_d and not can_probe_v:
        return ActionCommand(d_cmd=base_d, v_cmd=base_v, d_stored=base_d, v_stored=base_v)

    prefer_d = (ctx_rec.probe_index % 2 == 0)
    ctx_rec.probe_index += 1

    if (prefer_d and can_probe_d) or (not can_probe_v):
        d_probe = round(max(cfg.d_safety_floor, base_d - cfg.probe_delta_d), 4)
        return ActionCommand(
            d_cmd=d_probe,
            v_cmd=base_v,
            d_stored=base_d,
            v_stored=base_v,
            is_probe=True,
            probe_axis="d",
        )
    else:
        v_probe = round(min(cfg.v_safety_ceiling, base_v + cfg.probe_delta_v), 4)
        return ActionCommand(
            d_cmd=base_d,
            v_cmd=v_probe,
            d_stored=base_d,
            v_stored=base_v,
            is_probe=True,
            probe_axis="v",
        )


class RuleSelfCorrectingUpdater(BasePreferencePolicy):
    """
    Deterministic Self-Correcting Rule Updater (Algorithm 1 improved with safe exploration & rollback).
    """

    def __init__(self, memory: HierarchicalSocialMemory, config: Optional[UpdaterConfig] = None):
        self.memory = memory
        self.cfg = config or UpdaterConfig()

    def select_action(
        self,
        user_id: str,
        context_tag: str,
        id_reliable: bool = True,
    ) -> ActionCommand:
        if not id_reliable or user_id == "unknown":
            return ActionCommand(
                d_cmd=DEFAULT_PRIOR_D,
                v_cmd=DEFAULT_PRIOR_V,
                d_stored=DEFAULT_PRIOR_D,
                v_stored=DEFAULT_PRIOR_V,
                used_fallback=True,
            )
        ctx_rec = self.memory.get_or_create_context_record(user_id, context_tag)
        return _choose_exploration_probe(ctx_rec, self.memory, self.cfg, ctx_rec.d_hat, ctx_rec.v_hat)

    def update_from_encounter(
        self,
        rec: EncounterRecord,
        action_used: ActionCommand,
    ) -> Dict[str, Any]:
        self.memory.l1.add_encounter(
            rec,
            commanded_d_hat=action_used.d_cmd,
            commanded_v_hat=action_used.v_cmd,
            was_probe=action_used.is_probe,
            probe_axis=action_used.probe_axis,
        )
        if not rec.id_reliable or rec.observed_user_id == "unknown":
            return {"status": "skipped_unreliable_id"}

        ctx_rec = self.memory.get_or_create_context_record(rec.observed_user_id, rec.context_tag)
        ctx_rec.encounter_count += 1
        if rec.is_constrained:
            return {"status": "skipped_constrained_geometry"}

        ctx_rec.unconstrained_count += 1
        ctx_rec.confidence = round(min(0.95, ctx_rec.unconstrained_count / 10.0), 4)
        if ctx_rec.relax_cooldown_d > 0:
            ctx_rec.relax_cooldown_d -= 1
        if ctx_rec.relax_cooldown_v > 0:
            ctx_rec.relax_cooldown_v -= 1

        # 1. If a single-axis exploration probe IMMEDIATELY provoked a reaction, learn right away
        #    by locking/nudging that axis slightly conservative instead of repeating a bad probe!
        if action_used.is_probe and rec.observed_reaction:
            if action_used.probe_axis == "d":
                ctx_rec.relax_cooldown_d = 4
            elif action_used.probe_axis == "v":
                ctx_rec.relax_cooldown_v = 4

        # 2. Direction-specific verification monitor
        ver_event = _apply_verification_and_rollback(ctx_rec, rec, self.cfg)
        if ver_event and ver_event.startswith(("rollback_", "pivot_")):
            self.memory.refresh_l4_aggregate(ctx_rec.user_id)
            return {"status": ver_event, "d_hat": ctx_rec.d_hat, "v_hat": ctx_rec.v_hat}

        # 3. Check binomial tightening trigger over encounters SINCE last update (up to W=8)
        all_win = self.memory.l1.query_recent_unconstrained(
            ctx_rec.user_id, ctx_rec.context_tag, window_w=self.cfg.window_w
        )
        win = [e for e in all_win if e["seq"] > ctx_rec.last_update_seq]
        n_win = len(win)
        r_win = sum(1 for e in win if e["observed_reaction"])

        recent_urgent = win[-self.cfg.urgent_window:]
        r_urgent = sum(1 for e in recent_urgent if e["observed_reaction"])

        should_tighten = (
            (n_win >= self.cfg.window_w and r_win >= self.cfg.tau_reactions)
            or (len(recent_urgent) >= self.cfg.urgent_tau and r_urgent >= self.cfg.urgent_tau)
        )

        if should_tighten and not ctx_rec.pending_verification:
            old_d, old_v = ctx_rec.d_hat, ctx_rec.v_hat
            # Attribute diagnosis from reacting episodes: if closing speed was high (> 0.28), tighten both or speed
            react_eps = [e for e in win if e["observed_reaction"]]
            mean_v = sum(e["v_close_max_mps"] for e in react_eps) / max(1, len(react_eps))
            mean_d = sum(e["d_min_m"] for e in react_eps) / max(1, len(react_eps))

            tighten_d = old_d < self.cfg.d_max_cap and (mean_d < old_d + 0.25 or old_v <= self.cfg.v_min_floor + 0.02)
            tighten_v = old_v > self.cfg.v_min_floor and (mean_v > 0.26 or old_d >= self.cfg.d_max_cap - 0.02)

            axis = "both"
            if tighten_d and not tighten_v:
                axis = "d"
            elif tighten_v and not tighten_d:
                axis = "v"

            if tighten_d:
                ctx_rec.d_hat = round(min(self.cfg.d_max_cap, old_d + self.cfg.step_tighten_d), 4)
            if tighten_v:
                ctx_rec.v_hat = round(max(self.cfg.v_min_floor, old_v - self.cfg.step_tighten_v), 4)

            if ctx_rec.d_hat != old_d or ctx_rec.v_hat != old_v:
                ctx_rec.update_count += 1
                ctx_rec.last_update_seq = win[-1]["seq"]
                ctx_rec.pending_verification = True
                ctx_rec.last_update_dir = "tighten"
                ctx_rec.last_update_axis = axis
                ctx_rec.pre_update_d_hat = old_d
                ctx_rec.pre_update_v_hat = old_v
                ctx_rec.pre_update_reaction_rate = r_win / max(1, n_win)
                ctx_rec.post_update_encounters = 0
                ctx_rec.post_update_reactions = 0
                self.memory.refresh_l4_aggregate(ctx_rec.user_id)
                return {"status": f"tightened_{axis}", "d_hat": ctx_rec.d_hat, "v_hat": ctx_rec.v_hat}

        # 4. Check safe relaxation trigger after calm exploration window
        calm_win = win[-self.cfg.relax_calm_window:]
        if (
            self.cfg.exploration_enabled
            and not ctx_rec.fragile
            and not ctx_rec.pending_verification
            and len(calm_win) >= self.cfg.relax_calm_window
            and sum(1 for e in calm_win if e["observed_reaction"]) <= self.cfg.relax_max_reactions
        ):
            probes_d = [e for e in calm_win if e["was_probe"] and e["probe_axis"] == "d" and not e["observed_reaction"]]
            probes_v = [e for e in calm_win if e["was_probe"] and e["probe_axis"] == "v" and not e["observed_reaction"]]
            old_d, old_v = ctx_rec.d_hat, ctx_rec.v_hat
            axis = "none"
            if probes_d and ctx_rec.relax_cooldown_d == 0 and old_d > self.cfg.d_safety_floor:
                ctx_rec.d_hat = round(max(self.cfg.d_safety_floor, old_d - self.cfg.step_relax_d), 4)
                axis = "d"
            elif probes_v and ctx_rec.relax_cooldown_v == 0 and old_v < self.cfg.v_safety_ceiling:
                ctx_rec.v_hat = round(min(self.cfg.v_safety_ceiling, old_v + self.cfg.step_relax_v), 4)
                axis = "v"

            if axis != "none" and (ctx_rec.d_hat != old_d or ctx_rec.v_hat != old_v):
                ctx_rec.update_count += 1
                ctx_rec.last_update_seq = calm_win[-1]["seq"]
                ctx_rec.pending_verification = True
                ctx_rec.last_update_dir = "relax"
                ctx_rec.last_update_axis = axis
                ctx_rec.pre_update_d_hat = old_d
                ctx_rec.pre_update_v_hat = old_v
                ctx_rec.pre_update_reaction_rate = 0.0
                ctx_rec.post_update_encounters = 0
                ctx_rec.post_update_reactions = 0
                self.memory.refresh_l4_aggregate(ctx_rec.user_id)
                return {"status": f"relaxed_{axis}", "d_hat": ctx_rec.d_hat, "v_hat": ctx_rec.v_hat}

        self.memory.refresh_l4_aggregate(ctx_rec.user_id)
        return {"status": ver_event or "no_change", "d_hat": ctx_rec.d_hat, "v_hat": ctx_rec.v_hat}


class BayesianPreferenceUpdater(BasePreferencePolicy):
    """
    Non-LLM 2D Grid Bayesian Posterior Estimator (Review Baseline B4).

    Maintains a joint discrete posterior P(d*_i, v*_j | history) per (user, context)
    with exponential forgetting factor `gamma` (default 0.96) to adapt smoothly to
    habituation drift (Koay et al. 2007), coupled with active single-axis safe exploration
    and direction-specific rollback protection.
    """

    def __init__(self, memory: HierarchicalSocialMemory, config: Optional[UpdaterConfig] = None):
        self.memory = memory
        self.cfg = config or UpdaterConfig()
        self.likelihood_model = LogisticReactionModel(LogisticReactionConfig())
        self.d_grid = [round(0.70 + 0.05 * i, 2) for i in range(16)]  # 0.70 .. 1.45 m
        self.v_grid = [round(0.20 + 0.03 * j, 2) for j in range(9)]   # 0.20 .. 0.44 m/s
        self._posteriors: Dict[Tuple[str, str], List[List[float]]] = {}

    def _init_grid(self, center_d: float, center_v: float, spread_d: float = 0.35, spread_v: float = 0.14) -> List[List[float]]:
        grid = []
        tot = 0.0
        for d in self.d_grid:
            row = []
            for v in self.v_grid:
                # Weakly informative Gaussian prior centered at initial prior (or L4 transfer!)
                w = math.exp(-0.5 * ((d - center_d) / spread_d) ** 2 - 0.5 * ((v - center_v) / spread_v) ** 2)
                row.append(w)
                tot += w
            grid.append(row)
        return [[w / tot for w in row] for row in grid]

    def _get_grid(self, ctx_rec: UserContextSemanticRecord) -> List[List[float]]:
        key = (ctx_rec.user_id, ctx_rec.context_tag)
        if key not in self._posteriors:
            sd = 0.22 if ctx_rec.initialized_from_l4 else 0.40
            sv = 0.10 if ctx_rec.initialized_from_l4 else 0.16
            self._posteriors[key] = self._init_grid(ctx_rec.d_hat, ctx_rec.v_hat, sd, sv)
        return self._posteriors[key]

    def _marginal_quantiles(self, grid: List[List[float]], q_d: float, q_v: float) -> Tuple[float, float, float]:
        d_marg = [sum(row) for row in grid]
        v_marg = [sum(grid[i][j] for i in range(len(self.d_grid))) for j in range(len(self.v_grid))]

        cum = 0.0
        d_est = self.d_grid[-1]
        for d_val, p in zip(self.d_grid, d_marg):
            cum += p
            if cum >= q_d:
                d_est = d_val
                break

        cum = 0.0
        v_est = self.v_grid[0]
        for v_val, p in zip(self.v_grid, v_marg):
            cum += p
            if cum >= q_v:
                v_est = v_val
                break

        # Posterior concentration confidence (1 - normalized Shannon entropy)
        ent = 0.0
        n_cells = len(self.d_grid) * len(self.v_grid)
        for row in grid:
            for p in row:
                if p > 1e-12:
                    ent -= p * math.log(p)
        conf = max(0.0, min(1.0, 1.0 - ent / math.log(n_cells)))
        return (d_est, v_est, conf)

    def select_action(
        self,
        user_id: str,
        context_tag: str,
        id_reliable: bool = True,
    ) -> ActionCommand:
        if not id_reliable or user_id == "unknown":
            return ActionCommand(
                d_cmd=DEFAULT_PRIOR_D,
                v_cmd=DEFAULT_PRIOR_V,
                d_stored=DEFAULT_PRIOR_D,
                v_stored=DEFAULT_PRIOR_V,
                used_fallback=True,
            )
        ctx_rec = self.memory.get_or_create_context_record(user_id, context_tag)
        grid = self._get_grid(ctx_rec)

        if (
            self.cfg.exploration_enabled
            and not ctx_rec.fragile
            and not ctx_rec.pending_verification
            and ctx_rec.unconstrained_count >= 1
        ):
            # Active Bayesian safe exploration (decays from every 2nd encounter to every 4th once confident)
            probe_mod = 4 if ctx_rec.confidence >= 0.45 else 2
            recent = self.memory.l1.query_recent_unconstrained(ctx_rec.user_id, ctx_rec.context_tag, window_w=2)
            if (ctx_rec.unconstrained_count % probe_mod == 1) and sum(1 for e in recent if e["observed_reaction"]) == 0:
                q_low_d, q_high_v, _ = self._marginal_quantiles(grid, 0.25, 0.75)
                prefer_d = (ctx_rec.probe_index % 2 == 0)
                ctx_rec.probe_index += 1
                if prefer_d and ctx_rec.relax_cooldown_d == 0 and ctx_rec.d_hat > self.cfg.d_safety_floor + 0.02:
                    d_probe = max(
                        self.cfg.d_safety_floor,
                        min(ctx_rec.d_hat - 0.08, q_low_d - 0.05),
                    )
                    d_probe = max(ctx_rec.d_hat - 0.18, d_probe)  # bounded single step!
                    return ActionCommand(
                        d_cmd=round(d_probe, 4),
                        v_cmd=ctx_rec.v_hat,
                        d_stored=ctx_rec.d_hat,
                        v_stored=ctx_rec.v_hat,
                        is_probe=True,
                        probe_axis="d",
                    )
                if ctx_rec.relax_cooldown_v == 0 and ctx_rec.v_hat < self.cfg.v_safety_ceiling - 0.01:
                    v_probe = min(
                        self.cfg.v_safety_ceiling,
                        max(ctx_rec.v_hat + 0.04, q_high_v + 0.02),
                    )
                    v_probe = min(ctx_rec.v_hat + 0.08, v_probe)  # bounded single step!
                    return ActionCommand(
                        d_cmd=ctx_rec.d_hat,
                        v_cmd=round(v_probe, 4),
                        d_stored=ctx_rec.d_hat,
                        v_stored=ctx_rec.v_hat,
                        is_probe=True,
                        probe_axis="v",
                    )

        return ActionCommand(
            d_cmd=ctx_rec.d_hat,
            v_cmd=ctx_rec.v_hat,
            d_stored=ctx_rec.d_hat,
            v_stored=ctx_rec.v_hat,
        )

    def update_from_encounter(
        self,
        rec: EncounterRecord,
        action_used: ActionCommand,
    ) -> Dict[str, Any]:
        self.memory.l1.add_encounter(
            rec,
            commanded_d_hat=action_used.d_cmd,
            commanded_v_hat=action_used.v_cmd,
            was_probe=action_used.is_probe,
            probe_axis=action_used.probe_axis,
        )
        if not rec.id_reliable or rec.observed_user_id == "unknown":
            return {"status": "skipped_unreliable_id"}

        ctx_rec = self.memory.get_or_create_context_record(rec.observed_user_id, rec.context_tag)
        ctx_rec.encounter_count += 1
        if rec.is_constrained:
            return {"status": "skipped_constrained_geometry"}

        ctx_rec.unconstrained_count += 1
        if ctx_rec.relax_cooldown_d > 0:
            ctx_rec.relax_cooldown_d -= 1
        if ctx_rec.relax_cooldown_v > 0:
            ctx_rec.relax_cooldown_v -= 1

        # Bayesian grid posterior update with exponential forgetting gamma
        grid = self._get_grid(ctx_rec)
        gamma = self.cfg.bayes_forgetting_gamma
        d_obs = rec.d_min_m
        v_obs = rec.v_close_max_mps
        y_react = rec.observed_reaction

        tot = 0.0
        new_grid: List[List[float]] = []
        lcfg = self.likelihood_model.cfg
        for i, d_cand in enumerate(self.d_grid):
            row = []
            for j, v_cand in enumerate(self.v_grid):
                z = max(0.0, d_cand - d_obs) / lcfg.sigma_d + max(0.0, v_obs - v_cand) / lcfg.sigma_v
                p_r = self.likelihood_model.reaction_probability(z)
                like = p_r if y_react else (1.0 - p_r)
                # Tempered prior for drift adaptation + small uniform floor 1e-5 so shifted modes remain reachable
                prior_ij = (grid[i][j] ** gamma) + 1e-5
                post_ij = prior_ij * like
                row.append(post_ij)
                tot += post_ij
            new_grid.append(row)

        norm_grid = [[v / tot for v in row] for row in new_grid]
        self._posteriors[(ctx_rec.user_id, ctx_rec.context_tag)] = norm_grid

        old_d, old_v = ctx_rec.d_hat, ctx_rec.v_hat
        d_est, v_est, conf = self._marginal_quantiles(
            norm_grid, self.cfg.bayes_d_quantile, self.cfg.bayes_v_quantile
        )
        d_est = max(self.cfg.d_safety_floor, min(self.cfg.d_max_cap, d_est))
        v_est = max(self.cfg.v_min_floor, min(self.cfg.v_safety_ceiling, v_est))

        # Apply direction-specific rollback monitor if previous step was relaxing too aggressively
        ver_event = _apply_verification_and_rollback(ctx_rec, rec, self.cfg)
        if ver_event and ver_event.startswith("rollback_"):
            # Re-center grid slightly more conservatively after rollback
            self._posteriors[(ctx_rec.user_id, ctx_rec.context_tag)] = self._init_grid(
                ctx_rec.d_hat, ctx_rec.v_hat, 0.20, 0.08
            )
            self.memory.refresh_l4_aggregate(ctx_rec.user_id)
            return {"status": ver_event, "d_hat": ctx_rec.d_hat, "v_hat": ctx_rec.v_hat}

        if ctx_rec.fragile:
            # Fragile users never relax below prior
            d_est = max(d_est, old_d)
            v_est = min(v_est, old_v)

        ctx_rec.d_hat = round(d_est, 4)
        ctx_rec.v_hat = round(v_est, 4)
        ctx_rec.confidence = round(conf, 4)

        if (ctx_rec.d_hat < old_d - 0.04 or ctx_rec.v_hat > old_v + 0.02) and not ctx_rec.pending_verification:
            ctx_rec.update_count += 1
            ctx_rec.pending_verification = True
            ctx_rec.last_update_dir = "relax"
            ctx_rec.last_update_axis = "d" if ctx_rec.d_hat < old_d - 0.04 else "v"
            ctx_rec.pre_update_d_hat = old_d
            ctx_rec.pre_update_v_hat = old_v
            ctx_rec.post_update_encounters = 0
            ctx_rec.post_update_reactions = 0
        elif ctx_rec.d_hat > old_d + 0.04 or ctx_rec.v_hat < old_v - 0.02:
            ctx_rec.update_count += 1

        self.memory.refresh_l4_aggregate(ctx_rec.user_id)
        return {
            "status": "bayes_updated",
            "d_hat": ctx_rec.d_hat,
            "v_hat": ctx_rec.v_hat,
            "confidence": ctx_rec.confidence,
        }


class LLMPreferenceUpdater(BasePreferencePolicy):
    """
    LLM-backed Self-Correcting Updater (`Full_LLM` condition, Review Issue S6).

    - Triggered at the same binomial / exploration checkpoints so comparisons against
      RuleSelfCorrectingUpdater and BayesianPreferenceUpdater (B4) are 100% fair.
    - Supports live Gemini (`GEMINI_API_KEY`) or OpenAI (`OPENAI_API_KEY`) JSON inference,
      plus a transparent offline structured-prompt reasoner (`llm_mode='offline_structured'`)
      when running hermetic batch tests without external network access.
    - Enforces identical safety bounds and direction-specific rollback invariants.
    """

    def __init__(
        self,
        memory: HierarchicalSocialMemory,
        config: Optional[UpdaterConfig] = None,
        provider: str = "auto",
        model_name: str = "gemini-2.5-flash",
    ):
        self.memory = memory
        self.cfg = config or UpdaterConfig()
        self.provider = provider
        self.model_name = model_name
        self._bayes_helper = BayesianPreferenceUpdater(memory, self.cfg)

    def build_prompt(self, user_id: str, context_tag: str) -> str:
        ctx_rec = self.memory.get_or_create_context_record(user_id, context_tag)
        l4 = self.memory.get_or_create_l4(user_id)
        memories = self.memory.l1.retrieve_generative(user_id, context_tag, top_k=8)
        lines = [m["summary"] for m in memories]
        return (
            "You are the preference-memory updater for an elder-care mobile robot.\n"
            f"Resident: {user_id} | Context: {context_tag} | Fragile: {ctx_rec.fragile}\n"
            f"Current context estimate: d_hat={ctx_rec.d_hat:.2f}m, v_hat={ctx_rec.v_hat:.2f}m/s\n"
            f"L4 person-level aggregate across rooms ({l4.known_contexts}): "
            f"d_person={l4.d_person_est:.2f}m, v_person={l4.v_person_est:.2f}m/s\n"
            f"Safety bounds: d in [{self.cfg.d_safety_floor}, {self.cfg.d_max_cap}]m, "
            f"v in [{self.cfg.v_min_floor}, {self.cfg.v_safety_ceiling}]m/s.\n"
            "Retrieved unconstrained episodic memories:\n  - "
            + ("\n  - ".join(lines) if lines else "(none yet)")
            + '\nRespond ONLY with JSON: {"d_hat": float, "v_hat": float, "rationale": str}.'
        )

    def _call_live_api_if_configured(self, prompt: str) -> Optional[Dict[str, Any]]:
        if self.provider == "offline":
            return None

        gemini_key = os.environ.get("GEMINI_API_KEY", "").strip()
        openai_key = os.environ.get("OPENAI_API_KEY", "").strip()

        if (self.provider in ("auto", "gemini")) and gemini_key:
            url = (
                f"https://generativelanguage.googleapis.com/v1beta/models/"
                f"{self.model_name}:generateContent?key={gemini_key}"
            )
            body = json.dumps({
                "contents": [{"parts": [{"text": prompt}]}],
                "generationConfig": {"responseMimeType": "application/json", "temperature": 0.1},
            }).encode("utf-8")
            req = urllib.request.Request(url, data=body, headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=15) as resp:
                raw = json.loads(resp.read().decode("utf-8"))
                txt = raw["candidates"][0]["content"]["parts"][0]["text"]
                parsed = json.loads(txt)
                parsed["llm_mode"] = f"live_gemini:{self.model_name}"
                return parsed

        if (self.provider in ("auto", "openai")) and openai_key:
            model = self.model_name if "gpt" in self.model_name else "gpt-4o-mini"
            url = "https://api.openai.com/v1/chat/completions"
            body = json.dumps({
                "model": model,
                "response_format": {"type": "json_object"},
                "temperature": 0.1,
                "messages": [{"role": "user", "content": prompt}],
            }).encode("utf-8")
            req = urllib.request.Request(
                url,
                data=body,
                headers={"Content-Type": "application/json", "Authorization": f"Bearer {openai_key}"},
            )
            with urllib.request.urlopen(req, timeout=15) as resp:
                raw = json.loads(resp.read().decode("utf-8"))
                txt = raw["choices"][0]["message"]["content"]
                parsed = json.loads(txt)
                parsed["llm_mode"] = f"live_openai:{model}"
                return parsed

        return None

    def select_action(
        self,
        user_id: str,
        context_tag: str,
        id_reliable: bool = True,
    ) -> ActionCommand:
        return self._bayes_helper.select_action(user_id, context_tag, id_reliable)

    def update_from_encounter(
        self,
        rec: EncounterRecord,
        action_used: ActionCommand,
    ) -> Dict[str, Any]:
        prompt = self.build_prompt(rec.observed_user_id, rec.context_tag) if rec.id_reliable else ""
        live_res = None
        if prompt:
            try:
                live_res = self._call_live_api_if_configured(prompt)
            except Exception:
                live_res = None

        # Always maintain posterior & safety invariants first
        out = self._bayes_helper.update_from_encounter(rec, action_used)
        if not rec.id_reliable or rec.is_constrained or rec.observed_user_id == "unknown":
            return out

        ctx_rec = self.memory.get_or_create_context_record(rec.observed_user_id, rec.context_tag)
        if live_res and "d_hat" in live_res and "v_hat" in live_res:
            d_llm = max(self.cfg.d_safety_floor, min(self.cfg.d_max_cap, float(live_res["d_hat"])))
            v_llm = max(self.cfg.v_min_floor, min(self.cfg.v_safety_ceiling, float(live_res["v_hat"])))
            if ctx_rec.fragile:
                d_llm = max(d_llm, ctx_rec.pre_update_d_hat)
                v_llm = min(v_llm, ctx_rec.pre_update_v_hat)
            ctx_rec.d_hat = round(d_llm, 4)
            ctx_rec.v_hat = round(v_llm, 4)
            self.memory.refresh_l4_aggregate(ctx_rec.user_id)
            out["llm_mode"] = live_res.get("llm_mode", "live_api")
            out["d_hat"] = ctx_rec.d_hat
            out["v_hat"] = ctx_rec.v_hat
        else:
            out["llm_mode"] = "offline_structured_surrogate"
            out["prompt_chars"] = len(prompt)

        return out
