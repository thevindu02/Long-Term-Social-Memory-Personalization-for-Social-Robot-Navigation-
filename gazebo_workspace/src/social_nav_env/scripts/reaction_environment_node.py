#!/usr/bin/env python3
"""
Standalone Simulated-Environment Reaction Node (Ground-Truth Human Side ONLY).

Maintains strict non-circularity:
- Owns HiddenResidentProfile(d*, v*) & ResidentReactionTracker in a separate OS process
  from the robot's OnlineEncounterLogger and memory updater.
- Configures per-episode hidden profiles via latched /hunav_hidden_profiles (JSON).
- Subscribes to /robot_states and /human_states and publishes /hunav_reaction_overrides
  to hunav_agent_manager, plus /hunav_ground_truth_audit for post-hoc evaluation metrics.
"""

import json
import os
import sys
from typing import Dict, Optional

# Ensure workspace root is importable when run from install/social_nav_env/lib/social_nav_env
for cand in (
    "/home/rosdev/gazebo_workspace",
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..")),
):
    if os.path.isdir(os.path.join(cand, "social_memory")) and cand not in sys.path:
        sys.path.insert(0, cand)

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from std_msgs.msg import String
from hunav_msgs.msg import Agents, Agent

from social_memory.reaction_model import (
    HiddenResidentProfile,
    ResidentReactionTracker,
    make_profile_from_literature,
)


class ReactionEnvironmentNode(Node):
    def __init__(self):
        super().__init__(
            "reaction_environment_node",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.enabled: bool = False
        self.tracker: Optional[ResidentReactionTracker] = None
        self.robot_state: Optional[Agent] = None
        self.human_states_msg: Optional[Agents] = None

        latched = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.cfg_sub = self.create_subscription(
            String, "/hunav_hidden_profiles", self.config_cb, latched
        )
        self.override_pub = self.create_publisher(String, "/hunav_reaction_overrides", latched)
        self.audit_pub = self.create_publisher(String, "/hunav_reaction_audit", latched)

        self.robot_sub = self.create_subscription(Agent, "/robot_states", self.robot_cb, 10)
        self.agents_sub = self.create_subscription(Agents, "/human_states", self.agents_cb, 10)
        self.timer = self.create_timer(0.05, self.step_cb)
        self.get_logger().info("ReactionEnvironmentNode initialized (standing by for /hunav_hidden_profiles)")

    def robot_cb(self, msg: Agent):
        self.robot_state = msg

    def agents_cb(self, msg: Agents):
        self.human_states_msg = msg

    def config_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f"Invalid JSON on /hunav_hidden_profiles: {exc}")
            return

        self.enabled = bool(data.get("enabled", False))
        seed = int(data.get("seed", 42))
        if not self.enabled:
            self.tracker = None
            out = String()
            out.data = json.dumps({"mode": "legacy", "agents": {}})
            self.override_pub.publish(out)
            return

        profiles: Dict[str, HiddenResidentProfile] = {}
        for ag_name, p_spec in data.get("profiles", {}).items():
            res_id = str(p_spec.get("resident_id", ag_name))
            if "d_star" in p_spec and "v_star" in p_spec:
                profiles[ag_name] = HiddenResidentProfile(
                    resident_id=res_id,
                    agent_name=ag_name,
                    d_star=float(p_spec["d_star"]),
                    v_star=float(p_spec["v_star"]),
                    profile_key=str(p_spec.get("profile_key", "custom")),
                    fragile=bool(p_spec.get("fragile", False)),
                )
            else:
                pkey = str(p_spec.get("profile_key", "lit_stranger"))
                profiles[ag_name] = make_profile_from_literature(
                    resident_id=res_id,
                    agent_name=ag_name,
                    profile_key=pkey,
                    d_offset=float(p_spec.get("d_offset", 0.0)),
                    v_offset=float(p_spec.get("v_offset", 0.0)),
                )

        self.tracker = ResidentReactionTracker(profiles=profiles, seed=seed)
        # Immediately put AgentManager into preference mode before encounter begins
        init_ov = {
            "mode": "preference",
            "agents": {
                ag: {"active": False, "force_scale": 0.0, "speed_scale": 1.0, "lateral_sign": 1.0}
                for ag in profiles
            },
        }
        out = String()
        out.data = json.dumps(init_ov)
        self.override_pub.publish(out)
        self.get_logger().info(
            f"Configured preference reaction tracker (seed={seed}, agents={list(profiles.keys())})"
        )

    def step_cb(self):
        if not self.enabled or self.tracker is None:
            return
        if self.robot_state is None or self.human_states_msg is None:
            return
        t_now = self.get_clock().now().nanoseconds / 1e9
        if t_now <= 0.0:
            return

        r_pos = (self.robot_state.position.position.x, self.robot_state.position.position.y)
        r_vel = (self.robot_state.velocity.linear.x, self.robot_state.velocity.linear.y)
        h_dict = {
            a.name: {
                "pos": (a.position.position.x, a.position.position.y),
                "vel": (a.velocity.linear.x, a.velocity.linear.y),
                "heading": float(a.yaw),
            }
            for a in self.human_states_msg.agents
        }

        ov = self.tracker.step(t_now, r_pos, r_vel, h_dict)
        msg = String()
        msg.data = json.dumps({"mode": "preference", "agents": ov})
        self.override_pub.publish(msg)

        audit = String()
        audit.data = json.dumps({
            "t": round(t_now, 3),
            "active_states": ov,
            "completed_history": self.tracker.encounter_history,
        })
        self.audit_pub.publish(audit)


def main():
    rclpy.init()
    node = ReactionEnvironmentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
