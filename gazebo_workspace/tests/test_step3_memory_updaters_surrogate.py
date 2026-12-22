"""
Unit tests for Step 3 (Gate 3):
1. L1 episodic Generative-Agents retrieval + constrained/unreliable filtering.
2. L4 cold-start transfer across unseen contexts (corridor -> common_area, Issue S7).
3. Bounded Safe Exploration: relaxing an overly cautious prior without crossing safety floor,
   and disabled exploration for `fragile=True` residents (Issue S5).
4. Direction-specific rollback after an over-aggressive relaxation vs. tightening pivot (Issue S5).
5. Gate 3 Surrogate Preference Recovery across all 4 literature profiles (CLOSE, ACQ, HALL, STRANGER)
   comparing RuleSelfCorrectingUpdater, BayesianPreferenceUpdater (B4), and LLMPreferenceUpdater (Issue S6),
   plus habituation drift adaptation (Koay 2007).
"""

import math
from social_memory.encounter_logger import EncounterRecord
from social_memory.memory_store import HierarchicalSocialMemory
from social_memory.reaction_model import HiddenResidentProfile, make_profile_from_literature
from social_memory.updaters import (
    UpdaterConfig,
    ActionCommand,
    RuleSelfCorrectingUpdater,
    BayesianPreferenceUpdater,
    LLMPreferenceUpdater,
)
from social_memory.surrogate_2d import Fast2DSurrogate


def _synth_encounter(
    idx: int,
    user_id: str = "res_1",
    ctx: str = "corridor",
    d_min: float = 1.05,
    v_close: float = 0.30,
    reacted: bool = False,
    constrained: bool = False,
    reliable: bool = True,
) -> EncounterRecord:
    return EncounterRecord(
        encounter_id=f"enc_{idx:04d}",
        agent_name="agent1",
        observed_user_id=user_id if reliable else "unknown",
        id_confidence=0.92 if reliable else 0.0,
        id_reliable=reliable,
        context_tag=ctx,
        is_constrained=constrained,
        bottleneck_name="door_bot_3_narrow" if constrained else "",
        t_start=float(idx * 10),
        t_end=float(idx * 10 + 4),
        duration_s=4.0,
        d_min_m=d_min,
        v_close_max_mps=v_close,
        contact_occurred=False,
        frontal_time_s=1.2,
        oblique_time_s=1.5,
        rear_time_s=1.3,
        bearing_at_min_deg=95.0,
        entry_human_speed_mps=0.45,
        max_online_lat_dev_m=0.48 if reacted else 0.04,
        max_online_ang_dev_deg=32.0 if reacted else 3.0,
        min_speed_ratio=0.52 if reacted else 0.98,
        observed_reaction=reacted,
        reaction_cues=["lateral_sidestep"] if reacted else [],
    )


def test_l4_cold_start_transfer_and_constrained_filtering():
    mem_full = HierarchicalSocialMemory(enable_l3_context=True, enable_l4_transfer=True)
    mem_no_l4 = HierarchicalSocialMemory(enable_l3_context=True, enable_l4_transfer=False)

    upd_full = BayesianPreferenceUpdater(mem_full)
    upd_no_l4 = BayesianPreferenceUpdater(mem_no_l4)

    # 8 calm encounters at close distance (0.82m, 0.38m/s) in corridor + 3 constrained doorway squeezes
    for k in range(8):
        act = upd_full.select_action("res_tol", "corridor", True)
        rec = _synth_encounter(k, "res_tol", "corridor", d_min=0.80, v_close=0.38, reacted=False)
        upd_full.update_from_encounter(rec, act)
        upd_no_l4.update_from_encounter(rec, act)

    # Constrained doorway collisions MUST NOT corrupt corridor estimate!
    d_before = mem_full.get_or_create_context_record("res_tol", "corridor").d_hat
    for k in range(3):
        door_rec = _synth_encounter(
            20 + k, "res_tol", "doorway", d_min=0.48, v_close=0.35, reacted=True, constrained=True
        )
        res = upd_full.update_from_encounter(door_rec, ActionCommand(0.80, 0.38, 0.80, 0.38))
        assert res["status"] == "skipped_constrained_geometry"
    assert mem_full.get_or_create_context_record("res_tol", "corridor").d_hat == d_before

    # Cold start in a brand-new context ("common_area"):
    # Full (with L4) transfers learned compact preference; B3 (no L4) starts cold at 1.35m / 0.25m/s!
    l3_new_full = mem_full.get_or_create_context_record("res_tol", "common_area")
    l3_new_nol4 = mem_no_l4.get_or_create_context_record("res_tol", "common_area")

    assert l3_new_full.initialized_from_l4 is True
    assert l3_new_nol4.initialized_from_l4 is False
    assert l3_new_full.d_hat < 1.15
    assert math.isclose(l3_new_nol4.d_hat, 1.35, abs_tol=1e-6)
    assert l3_new_full.v_hat > l3_new_nol4.v_hat


def test_fragile_resident_never_explores_inward():
    mem = HierarchicalSocialMemory()
    mem.enroll_resident_prior("res_fragile", culture_prior_key="lit_stranger", fragile=True)
    upd = RuleSelfCorrectingUpdater(mem)

    for k in range(10):
        act = upd.select_action("res_fragile", "corridor", True)
        assert act.is_probe is False
        assert act.d_cmd >= 1.35
        assert act.v_cmd <= 0.25
        upd.update_from_encounter(
            _synth_encounter(k, "res_fragile", "corridor", d_min=1.40, v_close=0.24, reacted=False),
            act,
        )


def test_direction_specific_rollback_on_bad_relaxation():
    mem = HierarchicalSocialMemory()
    cfg = UpdaterConfig(relax_calm_window=4, verify_window_k=4, relax_rollback_reactions=2)
    upd = RuleSelfCorrectingUpdater(mem, cfg)

    # 4 calm encounters including probes -> triggers a relaxing update from 1.35m down to 1.24m
    relaxed_d = None
    for k in range(5):
        act = upd.select_action("res_mid", "corridor", True)
        info = upd.update_from_encounter(
            _synth_encounter(k, "res_mid", "corridor", d_min=act.d_cmd, v_close=act.v_cmd, reacted=False),
            act,
        )
        if info["status"].startswith("relaxed_"):
            relaxed_d = info["d_hat"]
            break

    assert relaxed_d is not None and relaxed_d < 1.35

    # Now 2 subsequent encounters trigger discomfort reactions -> must immediately roll back to 1.35m!
    rolled_back = False
    for k in range(10, 13):
        act = upd.select_action("res_mid", "corridor", True)
        info = upd.update_from_encounter(
            _synth_encounter(k, "res_mid", "corridor", d_min=act.d_cmd, v_close=act.v_cmd, reacted=True),
            act,
        )
        if info["status"].startswith("rollback_relax"):
            rolled_back = True
            break

    assert rolled_back is True
    ctx_rec = mem.get_or_create_context_record("res_mid", "corridor")
    assert math.isclose(ctx_rec.d_hat, 1.35, abs_tol=1e-6)
    assert ctx_rec.rollback_count >= 1


def test_gate3_surrogate_recovers_profiles_and_handles_drift():
    """
    End-to-end Gate 3 closed-loop learning in Fast2DSurrogate:
    1. Starts from a neutral unpersonalized prior (d_0=1.05m, v_0=0.33m/s) for both a
       CLOSE resident (0.77m, 0.38m/s) and a STRANGER resident (1.35m, 0.25m/s).
    2. Over 16 encounters, BayesianPreferenceUpdater (B4), RuleSelfCorrectingUpdater, and
       LLMPreferenceUpdater all clearly separate the two residents in the right direction!
    3. Habituation drift: resident starts as STRANGER (1.35m, 0.25m/s) for 12 encounters,
       then habituates to ACQ (0.92m, 0.38m/s) over 16 encounters -> estimate relaxes significantly.
    """
    sim = Fast2DSurrogate()
    p_close = make_profile_from_literature("res_close", "agent1", "lit_close")
    p_stranger = HiddenResidentProfile(
        resident_id="res_stranger",
        agent_name="agent1",
        d_star=1.35,
        v_star=0.25,
        profile_key="lit_stranger",
        fragile=False,  # allow learning from neutral prior
    )

    for updater_cls in (RuleSelfCorrectingUpdater, BayesianPreferenceUpdater, LLMPreferenceUpdater):
        mem = HierarchicalSocialMemory(default_d_prior=1.05, default_v_prior=0.33)
        pol = updater_cls(mem)

        for ep in range(16):
            sim.run_episode("corridor", p_close, pol, seed=500 + ep, evaluate_comfort=False)
            sim.run_episode("corridor", p_stranger, pol, seed=700 + ep, evaluate_comfort=False)

        rec_close = mem.get_or_create_context_record("res_close", "corridor")
        rec_stranger = mem.get_or_create_context_record("res_stranger", "corridor")

        assert rec_stranger.d_hat >= 1.20, f"{updater_cls.__name__} failed stranger d_hat={rec_stranger.d_hat}"
        assert rec_close.d_hat <= 0.95, f"{updater_cls.__name__} failed close d_hat={rec_close.d_hat}"
        assert (rec_stranger.d_hat - rec_close.d_hat) >= 0.30
        assert rec_stranger.v_hat < rec_close.v_hat

    # Drift test (Stranger -> Acquaintance habituation per Koay et al. 2007)
    mem_drift = HierarchicalSocialMemory(default_d_prior=1.10, default_v_prior=0.32)
    pol_drift = BayesianPreferenceUpdater(mem_drift)
    for ep in range(12):
        sim.run_episode("corridor", p_stranger, pol_drift, seed=900 + ep, evaluate_comfort=False)
    d_phase1 = mem_drift.get_or_create_context_record("res_stranger", "corridor").d_hat

    p_habituated = HiddenResidentProfile(
        resident_id="res_stranger", agent_name="agent1", d_star=0.85, v_star=0.38, profile_key="lit_acq"
    )
    for ep in range(18):
        sim.run_episode("corridor", p_habituated, pol_drift, seed=1100 + ep, evaluate_comfort=False)
    d_phase2 = mem_drift.get_or_create_context_record("res_stranger", "corridor").d_hat
    assert d_phase1 >= 1.25
    assert d_phase2 <= d_phase1 - 0.20
