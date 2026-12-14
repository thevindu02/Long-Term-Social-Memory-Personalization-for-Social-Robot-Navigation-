"""Unit tests for the Proxemic Speed Governor kinematics."""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.join(os.path.dirname(HERE), "src", "social_nav_env", "scripts")
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from proxemic_speed_governor import compute_governed_linear_vel  # noqa: E402


def test_governor_passthrough_when_disabled():
    humans = [{"name": "agent1", "pos": (1.5, 0.0)}]
    v_out = compute_governed_linear_vel(
        v_cmd=0.58,
        robot_pos=(0.0, 0.0),
        robot_yaw=0.0,
        humans=humans,
        default_v_hat=0.25,
        enabled=False,
    )
    assert math.isclose(v_out, 0.58, abs_tol=1e-6)


def test_governor_caps_head_on_closing_speed():
    humans = [{"name": "agent1", "pos": (2.0, 0.0)}]
    v_out = compute_governed_linear_vel(
        v_cmd=0.55,
        robot_pos=(0.0, 0.0),
        robot_yaw=0.0,
        humans=humans,
        per_agent_targets={"agent1": {"v_hat": 0.25, "d_hat": 1.35}},
        d_active=3.0,
        enabled=True,
    )
    assert math.isclose(v_out, 0.25, abs_tol=1e-6)


def test_governor_diagonal_projection_exact():
    # Human at 60 degrees off robot heading -> cos(60 deg) = 0.5.
    # For v_hat = 0.25 m/s, v_out can be up to 0.25 / 0.5 = 0.50 m/s while keeping v_close <= 0.25.
    humans = [{"name": "agent1", "pos": (1.0, math.sqrt(3.0))}]  # dist = 2.0m, angle = 60 deg
    v_out = compute_governed_linear_vel(
        v_cmd=0.60,
        robot_pos=(0.0, 0.0),
        robot_yaw=0.0,
        humans=humans,
        per_agent_targets={"agent1": {"v_hat": 0.25, "d_hat": 1.20}},
        d_active=3.0,
        enabled=True,
    )
    assert math.isclose(v_out, 0.50, abs_tol=1e-6)
    # Verify actual closing speed is exactly 0.25 m/s
    v_close = v_out * math.cos(math.radians(60.0))
    assert math.isclose(v_close, 0.25, abs_tol=1e-6)


def test_governor_does_not_throttle_when_moving_away_or_far():
    # Moving away (yaw = pi)
    humans = [{"name": "agent1", "pos": (1.5, 0.0)}]
    v_away = compute_governed_linear_vel(
        v_cmd=0.55,
        robot_pos=(0.0, 0.0),
        robot_yaw=math.pi,
        humans=humans,
        default_v_hat=0.25,
        d_active=3.0,
        enabled=True,
    )
    assert math.isclose(v_away, 0.55, abs_tol=1e-6)

    # Human outside d_active (3.5 m >= 3.0 m)
    v_far = compute_governed_linear_vel(
        v_cmd=0.55,
        robot_pos=(0.0, 0.0),
        robot_yaw=0.0,
        humans=[{"name": "agent1", "pos": (3.5, 0.0)}],
        default_v_hat=0.25,
        d_active=3.0,
        enabled=True,
    )
    assert math.isclose(v_far, 0.55, abs_tol=1e-6)
