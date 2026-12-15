"""
Unit tests for Step 2 (Gate 2):
1. Logistic preference-driven reaction model & profile separation curves (P1 vs P4).
2. Tick-rate invariance of ResidentReactionTracker (10 Hz vs 20 Hz).
3. BLE/RFID WristbandIdentityChannel (range gating, dropout, misidentification, conservative fallback).
4. OnlineEncounterLogger (non-circular trajectory reaction detection & doorway constraint flagging).
"""

import math
from social_memory.reaction_model import (
    LogisticReactionModel,
    ResidentReactionTracker,
    make_profile_from_literature,
)
from social_memory.identity_channel import (
    WristbandChannelConfig,
    WristbandIdentityChannel,
)
from social_memory.encounter_logger import OnlineEncounterLogger


def test_logistic_reaction_separates_close_from_stranger():
    """
    Gate 2 analytical separation check:
    At pass distance d = 1.05m and closing speed v_c = 0.30 m/s:
      - lit_close (d*=0.77m, v*=0.38m/s) has zero violation -> P(react) = p0 ~ 0.10
      - lit_stranger (d*=1.35m, v*=0.25m/s) has strong violation -> P(react) > 0.98
    """
    model = LogisticReactionModel()
    p_close_prof = make_profile_from_literature("res_close", "agent1", "lit_close")
    p_stranger_prof = make_profile_from_literature("res_stranger", "agent1", "lit_stranger")

    prob_close = model.encounter_reaction_prob_for_kinematics(1.05, 0.30, p_close_prof)
    prob_stranger = model.encounter_reaction_prob_for_kinematics(1.05, 0.30, p_stranger_prof)

    assert 0.08 <= prob_close <= 0.12
    assert prob_stranger >= 0.98
    assert (prob_stranger - prob_close) >= 0.85


def test_reaction_tracker_monte_carlo_and_tick_invariance():
    """
    Verifies across 300 seeds that ResidentReactionTracker empirical trigger rate
    matches LogisticReactionModel theoretical probability regardless of 10 Hz vs 20 Hz sampling.
    """
    prof = make_profile_from_literature("res_hall", "agent1", "lit_hall")  # d*=1.20, v*=0.25
    model = LogisticReactionModel()
    # Encounter with minimum distance 1.10m (delta_d = 0.10m -> z = 1.0 -> theoretical p = 0.50)
    expected_p = model.encounter_reaction_prob_for_kinematics(1.10, 0.20, prof)
    assert math.isclose(expected_p, 0.50, abs_tol=1e-6)

    hits_10hz = 0
    hits_20hz = 0
    n_trials = 300
    for s in range(n_trials):
        for dt, counter in ((0.10, "10hz"), (0.05, "20hz")):
            tr = ResidentReactionTracker({"agent1": prof}, seed=s)
            fired = False
            steps = int(round(3.0 / dt))
            for k in range(steps):
                t = k * dt
                # Distance sweeps from 3.2m down to 1.10m and back out to 3.4m
                u = abs(t - 1.5) / 1.5  # 1 -> 0 -> 1
                d = 1.10 + 2.30 * u
                ov = tr.step(t, (0.0, 0.0), (0.20, 0.0), {"agent1": {"pos": (d, 0.0), "vel": (-0.4, 0.0), "heading": math.pi}})
                if ov["agent1"]["triggered_in_encounter"]:
                    fired = True
            if fired:
                if counter == "10hz":
                    hits_10hz += 1
                else:
                    hits_20hz += 1

    # With identical latent threshold U per seed, 10Hz and 20Hz match almost 1:1 and match p=0.50
    assert hits_10hz == hits_20hz
    assert abs((hits_10hz / n_trials) - 0.50) < 0.06


def test_wristband_identity_channel_noise_and_fallback():
    cfg = WristbandChannelConfig(
        max_range_m=4.5,
        dropout_prob=0.20,
        misid_prob=0.20,
        confidence_threshold=0.60,
    )
    memory = {"res_A": (0.80, 0.38), "res_B": (1.10, 0.30)}

    # Out of range (> 4.5m) -> unknown & conservative fallback (1.35m, 0.25m/s)
    ch = WristbandIdentityChannel({"agent1": "res_A"}, roster_ids=["res_A", "res_B"], seed=1, config=cfg)
    obs_far = ch.observe("agent1", distance_m=5.2)
    assert obs_far.observed_id == "unknown"
    assert not obs_far.is_reliable
    dh, vh, fb = ch.resolve_navigation_target(obs_far, memory)
    assert fb is True and math.isclose(dh, 1.35) and math.isclose(vh, 0.25)

    # Statistical check over 250 independent encounters
    outcomes = {"correct": 0, "dropout": 0, "misidentified": 0}
    for s in range(250):
        ch.reset(seed=s)
        obs = ch.observe("agent1", distance_m=2.0)
        outcomes[obs.outcome_type] += 1
        if obs.outcome_type == "dropout":
            dh, vh, fb = ch.resolve_navigation_target(obs, memory)
            assert fb is True and dh == 1.35

    assert outcomes["correct"] > 110
    assert outcomes["dropout"] > 25
    assert outcomes["misidentified"] > 25


def test_online_encounter_logger_detects_reaction_and_doorway_constraint():
    logger = OnlineEncounterLogger()

    # 1. Calm unbothered corridor pass: human walks straight along y=0.5 from x=5 to x=-4 at -0.45 m/s
    for i in range(150):
        t = i * 0.1
        rx = -4.0 + 0.45 * t
        hx = 4.5 - 0.45 * t
        logger.step(
            t_sim=t,
            robot_pos=(rx, -0.5),
            robot_vel=(0.45, 0.0),
            human_states={"agent1": {"pos": (hx, 0.5), "vel": (-0.45, 0.0), "heading": math.pi}},
        )
    assert len(logger.completed_encounters) == 1
    calm = logger.completed_encounters[0]
    assert calm.observed_reaction is False
    assert calm.is_constrained is False
    assert calm.context_tag == "corridor"

    # 2. Reacting corridor pass: human swerves laterally by +0.42m and slows down when d < 2.0m
    logger.reset()
    for i in range(160):
        t = i * 0.1
        rx = -4.0 + 0.45 * t
        hx = 4.5 - 0.40 * t
        in_close = abs(hx - rx) < 1.8
        hy = 0.5 + (0.42 if in_close else 0.0)
        vy = 0.35 if in_close else 0.0
        vx = -0.22 if in_close else -0.45
        logger.step(
            t_sim=t,
            robot_pos=(rx, -0.4),
            robot_vel=(0.45, 0.0),
            human_states={"agent1": {"pos": (hx, hy), "vel": (vx, vy), "heading": math.atan2(vy, vx)}},
        )
    assert len(logger.completed_encounters) == 1
    reacted = logger.completed_encounters[0]
    assert reacted.observed_reaction is True
    assert "lateral_sidestep" in reacted.reaction_cues
    assert reacted.is_constrained is False

    # 3. Doorway bottleneck encounter near (3.0, -2.0) -> must flag is_constrained=True
    logger.reset()
    for i in range(50):
        t = i * 0.1
        ry = 0.0 - 0.30 * t
        hy = -4.0 + 0.35 * t
        logger.step(
            t_sim=t,
            robot_pos=(3.0, ry),
            robot_vel=(0.0, -0.30),
            human_states={"agent1": {"pos": (3.0, hy), "vel": (0.0, 0.35), "heading": math.pi / 2}},
        )
    logger.flush_all()
    assert len(logger.completed_encounters) >= 1
    door_enc = logger.completed_encounters[0]
    assert door_enc.is_constrained is True
    assert door_enc.context_tag == "doorway"
    assert door_enc.bottleneck_name == "door_bot_3_narrow"
