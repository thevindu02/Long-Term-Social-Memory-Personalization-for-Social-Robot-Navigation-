#!/usr/bin/env python3
"""
Proxemic Speed Governor node & pure kinematics helper functions.

Sits between Nav2's /cmd_vel output and Gazebo's /cmd_vel_governed input.
Enforces per-identity maximum closing speed v_hat_u whenever a human u is within
active interaction distance d < d_active (default 3.0 m), matching the definition
of closing speed in comfort_signals.signals.compute_approach_speed:
  v_close = max(0, (v * [cos(yaw), sin(yaw)]) . u_{r->h}) <= v_hat_u
"""

import json
import math
from typing import Dict, Tuple, List, Any, Optional


def compute_governed_linear_vel(
    v_cmd: float,
    robot_pos: Tuple[float, float],
    robot_yaw: float,
    humans: List[Dict[str, Any]],
    default_v_hat: float = 0.60,
    default_d_hat: float = 0.0,
    per_agent_targets: Optional[Dict[str, Dict[str, float]]] = None,
    d_active: float = 3.0,
    enabled: bool = True,
    yield_stop_margin: float = 0.0,
) -> float:
    """
    Pure, unit-testable velocity governor calculation.
    Args:
      v_cmd: requested linear.x velocity (m/s)
      robot_pos: (rx, ry) in world/map frame
      robot_yaw: robot heading (rad) in world/map frame
      humans: list of {'name': str, 'pos': (hx, hy)}
      default_v_hat: fallback closing speed cap (m/s)
      default_d_hat: fallback preferred distance (m)
      per_agent_targets: optional {agent_name: {'v_hat': float, 'd_hat': float}}
      d_active: active interaction range (m), matching comfort_signals (3.0 m)
      enabled: when False, returns v_cmd unchanged (vanilla B0 passthrough)
      yield_stop_margin: optional extra caution buffer inside d_hat
    Returns:
      Governed linear.x velocity (m/s)
    """
    if not enabled or v_cmd <= 0.0 or not humans:
        return v_cmd

    hx_dir = math.cos(robot_yaw)
    hy_dir = math.sin(robot_yaw)
    targets = per_agent_targets or {}
    v_allowed = v_cmd

    for h in humans:
        name = h.get("name", "")
        hx, hy = h["pos"]
        dx = hx - robot_pos[0]
        dy = hy - robot_pos[1]
        dist = math.hypot(dx, dy)
        if dist >= d_active or dist < 1e-6:
            continue

        ux = dx / dist
        uy = dy / dist
        cos_alpha = hx_dir * ux + hy_dir * uy
        if cos_alpha <= 0.05:
            # Robot is moving away or orthogonal -> zero closing velocity
            continue

        t_cfg = targets.get(name, {})
        v_hat = float(t_cfg.get("v_hat", default_v_hat))
        d_hat = float(t_cfg.get("d_hat", default_d_hat))
        if v_hat <= 0.0:
            continue

        # Exact projection bound so v_out * cos_alpha <= v_hat
        v_cap = v_hat / cos_alpha

        # Optional bottleneck yielding: if already inside safety floor & heading straight at human
        if yield_stop_margin > 0.0 and d_hat > 0.0 and dist < max(0.65, d_hat - yield_stop_margin) and cos_alpha > 0.5:
            v_cap = min(v_cap, max(0.0, v_hat * 0.4))

        if v_cap < v_allowed:
            v_allowed = v_cap

    return max(0.0, min(v_cmd, v_allowed))


def run_ros_node() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from hunav_msgs.msg import Agents, Agent

    class ProxemicSpeedGovernorNode(Node):
        def __init__(self):
            super().__init__(
                "proxemic_speed_governor",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            self.declare_parameter("enabled", True)
            self.declare_parameter("default_v_hat", 0.60)
            self.declare_parameter("default_d_hat", 0.0)
            self.declare_parameter("d_active", 3.0)

            self.enabled = bool(self.get_parameter("enabled").value)
            self.default_v_hat = float(self.get_parameter("default_v_hat").value)
            self.default_d_hat = float(self.get_parameter("default_d_hat").value)
            self.d_active = float(self.get_parameter("d_active").value)
            self.per_agent_targets: Dict[str, Dict[str, float]] = {}

            self.robot_pos: Optional[Tuple[float, float]] = None
            self.robot_yaw: float = 0.0
            self.humans: List[Dict[str, Any]] = []

            self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_governed", 10)
            self.cmd_sub = self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
            self.robot_sub = self.create_subscription(Agent, "/robot_states", self.robot_cb, 10)
            self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
            self.agents_sub = self.create_subscription(Agents, "/human_states", self.agents_cb, 10)

            latched = QoSProfile(
                depth=1,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                reliability=QoSReliabilityPolicy.RELIABLE,
            )
            self.targets_sub = self.create_subscription(String, "/proxemic_targets", self.targets_cb, latched)
            self.get_logger().info(
                f"ProxemicSpeedGovernor ready (enabled={self.enabled}, default_v_hat={self.default_v_hat:.2f} m/s)"
            )

        def robot_cb(self, msg: Agent):
            self.robot_pos = (msg.position.position.x, msg.position.position.y)
            self.robot_yaw = float(msg.yaw)

        def odom_cb(self, msg: Odometry):
            if self.robot_pos is None:
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
                cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                self.robot_pos = (p.x, p.y)
                self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

        def agents_cb(self, msg: Agents):
            self.humans = [
                {"name": a.name, "pos": (a.position.position.x, a.position.position.y)}
                for a in msg.agents
            ]

        def targets_cb(self, msg: String):
            try:
                data = json.loads(msg.data)
            except Exception as exc:
                self.get_logger().warn(f"Invalid JSON on /proxemic_targets: {exc}")
                return
            if "enabled" in data:
                self.enabled = bool(data["enabled"])
            if "default_v_hat" in data:
                self.default_v_hat = float(data["default_v_hat"])
            if "default_d_hat" in data:
                self.default_d_hat = float(data["default_d_hat"])
            agents_dict = data.get("agents", {})
            parsed: Dict[str, Dict[str, float]] = {}
            for k, val in agents_dict.items():
                if isinstance(val, dict):
                    parsed[k] = {
                        "d_hat": float(val.get("d_hat", self.default_d_hat)),
                        "v_hat": float(val.get("v_hat", self.default_v_hat)),
                    }
                elif isinstance(val, (int, float)):
                    parsed[k] = {"d_hat": float(val), "v_hat": self.default_v_hat}
            self.per_agent_targets = parsed

        def cmd_cb(self, msg: Twist):
            out = Twist()
            out.linear = msg.linear
            out.angular = msg.angular
            if self.enabled and self.robot_pos is not None and self.humans:
                out.linear.x = compute_governed_linear_vel(
                    v_cmd=msg.linear.x,
                    robot_pos=self.robot_pos,
                    robot_yaw=self.robot_yaw,
                    humans=self.humans,
                    default_v_hat=self.default_v_hat,
                    default_d_hat=self.default_d_hat,
                    per_agent_targets=self.per_agent_targets,
                    d_active=self.d_active,
                    enabled=self.enabled,
                )
            self.cmd_pub.publish(out)

    rclpy.init()
    node = ProxemicSpeedGovernorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run_ros_node()
