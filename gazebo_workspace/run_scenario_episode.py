#!/usr/bin/env python3
"""
Scenario episode runner supporting:
1. Project-owned experiment.yaml configuration & git commit provenance
2. AMCL pose logging alongside ground-truth Gazebo trajectories
3. Seed-driven start-pose & walking-speed stochasticity (--randomize-seed)
4. In-place HuNav + robot episode resets (/hunav_reset_episode) for persistent sessions
5. Runtime proxemic target publishing (/proxemic_targets) for Gate 1 actuator control
6. Offline scoring against both legacy and literature-grounded comfort profiles
"""

import argparse
import json
import math
import os
import subprocess
import sys
import time
from typing import Dict, Any, Optional

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import String
from action_msgs.msg import GoalStatus
from hunav_msgs.msg import Agents, Agent
from hunav_msgs.srv import ResetAgents

from comfort_signals.evaluator import (
    TimeSample,
    score_episode_all_profiles,
    get_git_commit_hash,
)
from comfort_signals.signals import check_contact, compute_distance
from episode_sampler import load_experiment_config, sample_episode_variation
from social_memory.identity_channel import WristbandChannelConfig, WristbandIdentityChannel
from social_memory.encounter_logger import OnlineEncounterLogger


class ScenarioRunner(Node):
    def __init__(self, output_dir: str):
        super().__init__(
            "scenario_runner",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.output_dir = output_dir
        self.cfg = load_experiment_config()

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.reset_ep_client = self.create_client(ResetAgents, "/hunav_reset_episode")
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        latched = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.targets_pub = self.create_publisher(String, "/proxemic_targets", latched)
        self.hidden_profiles_pub = self.create_publisher(String, "/hunav_hidden_profiles", latched)
        self.reaction_audit_sub = self.create_subscription(
            String, "/hunav_reaction_audit", self.reaction_audit_cb, latched
        )

        self.agents_sub = self.create_subscription(Agents, "/human_states", self.agents_cb, 10)
        self.robot_state_sub = self.create_subscription(Agent, "/robot_states", self.robot_state_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.amcl_sub = self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.amcl_cb, 10)

        cm_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.costmap_sub = self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self.costmap_cb, cm_qos
        )

        self.current_agents: Optional[Agents] = None
        self.current_robot_state: Optional[Agent] = None
        self.current_odom: Optional[Odometry] = None
        self.current_amcl: Optional[PoseWithCovarianceStamped] = None
        self.current_costmap: Optional[OccupancyGrid] = None
        self.latest_reaction_audit: Optional[Dict[str, Any]] = None
        self._episode_token: int = 0

        self.reset_episode_buffers()

    def reset_episode_buffers(self):
        self._episode_token += 1
        self.samples = []
        self.raw_human_paths = {}
        self.rtf_samples = []
        self.goal_handle = None
        self.nav_done = False
        self.nav_status = "PENDING"
        self.latest_reaction_audit = None

    def reaction_audit_cb(self, msg: String):
        try:
            self.latest_reaction_audit = json.loads(msg.data)
        except Exception:
            pass

    def agents_cb(self, msg):
        self.current_agents = msg

    def robot_state_cb(self, msg):
        self.current_robot_state = msg

    def odom_cb(self, msg):
        self.current_odom = msg

    def amcl_cb(self, msg):
        self.current_amcl = msg

    def costmap_cb(self, msg):
        self.current_costmap = msg

    def spin_sim_seconds(self, duration_sim_s: float, max_wall_s: float = 20.0):
        t0_sim = self.get_clock().now().nanoseconds / 1e9
        t0_wall = time.time()
        while (time.time() - t0_wall) < max_wall_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            now_sim = self.get_clock().now().nanoseconds / 1e9
            if (now_sim - t0_sim) >= duration_sim_s:
                break

    def wait_for_initial_topics(self, timeout: float = 60.0) -> bool:
        print("Waiting for clock, /robot_states, /human_states, and /odom...", flush=True)
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            ready = (
                self.current_agents is not None
                and self.current_robot_state is not None
                and self.current_odom is not None
                and self.get_clock().now().nanoseconds > 0
            )
            if ready:
                print("Core topics received!", flush=True)
                return True
        print("TIMEOUT waiting for initial topics!", flush=True)
        return False

    def wait_for_nav_ready(self, timeout: float = 60.0) -> bool:
        print("Waiting for NavigateToPose action server and costmap...", flush=True)
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.nav_client.wait_for_server(timeout_sec=0.2) and self.current_costmap is not None:
                print("Nav2 action server and costmap ready!", flush=True)
                return True
        print("TIMEOUT waiting for Nav2 action server!", flush=True)
        return False

    def publish_proxemic_targets(
        self,
        actuator_enabled: bool,
        d_hat: float,
        v_hat: float,
        per_agent: Optional[Dict[str, Dict[str, float]]] = None,
    ):
        payload = {
            "enabled": bool(actuator_enabled),
            "default_d_hat": float(d_hat if actuator_enabled else 0.0),
            "default_v_hat": float(v_hat if actuator_enabled else 0.60),
            "agents": per_agent or {},
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.targets_pub.publish(msg)
        self.spin_sim_seconds(0.3, max_wall_s=3.0)
        print(f"Published /proxemic_targets: {msg.data}", flush=True)

    def configure_environment_reactions(
        self,
        enabled: bool,
        seed: int,
        hidden_profiles: Optional[Dict[str, Dict[str, Any]]] = None,
    ):
        """Sends hidden resident profiles to the separate ReactionEnvironmentNode process."""
        payload = {
            "enabled": bool(enabled),
            "seed": int(seed),
            "profiles": hidden_profiles or {},
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.hidden_profiles_pub.publish(msg)
        self.spin_sim_seconds(0.25, max_wall_s=3.0)

    def cancel_active_goal(self):
        if self.goal_handle is not None and not self.nav_done:
            try:
                fut = self.goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
            except Exception:
                pass
        stop = Twist()
        for _ in range(3):
            self.cmd_pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.02)

    def reset_hunav_agents(self, sampled_humans: Dict[str, Dict[str, Any]]) -> bool:
        if not self.reset_ep_client.wait_for_service(timeout_sec=5.0):
            print("WARNING: /hunav_reset_episode service not available; skipping in-place agent reset.", flush=True)
            return False

        req = ResetAgents.Request()
        if self.current_robot_state is not None:
            req.robot = self.current_robot_state

        template_by_name = {}
        if self.current_agents is not None:
            for a in self.current_agents.agents:
                template_by_name[a.name] = a

        req.current_agents.header.frame_id = "map"
        req.current_agents.header.stamp = self.get_clock().now().to_msg()

        for h_name, h_spec in sampled_humans.items():
            ag = Agent()
            if h_name in template_by_name:
                t = template_by_name[h_name]
                ag.id = t.id
                ag.type = t.type
                ag.skin = t.skin
                ag.group_id = t.group_id
                ag.radius = t.radius
                ag.behavior = t.behavior
            else:
                ag.id = int(h_spec["id"])
                ag.type = Agent.PERSON
                ag.group_id = -1
                ag.radius = 0.40

            ag.name = h_name
            hx, hy, hyaw = h_spec["start"]
            ag.position.position.x = float(hx)
            ag.position.position.y = float(hy)
            ag.position.position.z = 0.8
            ag.position.orientation.z = math.sin(hyaw * 0.5)
            ag.position.orientation.w = math.cos(hyaw * 0.5)
            ag.yaw = float(hyaw)
            ag.desired_velocity = float(h_spec["desired_velocity"])
            ag.goal_radius = float(h_spec["goal_radius"])
            ag.cyclic_goals = False

            gx, gy = h_spec["goal"]
            gp = Pose()
            gp.position.x = float(gx)
            gp.position.y = float(gy)
            ag.goals = [gp]
            req.current_agents.agents.append(ag)

        fut = self.reset_ep_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        ok = bool(fut.result() and fut.result().ok)
        self.spin_sim_seconds(0.25, max_wall_s=3.0)
        print(f"In-place HuNav agent reset ok={ok}", flush=True)
        return ok

    def clear_costmaps(self):
        for srv_name in [
            "/global_costmap/clear_entirely_global_costmap",
            "/local_costmap/clear_entirely_local_costmap",
        ]:
            cli = self.create_client(ClearEntireCostmap, srv_name)
            if cli.wait_for_service(timeout_sec=2.0):
                fut = cli.call_async(ClearEntireCostmap.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)

    def teleport_robot(self, x: float, y: float, yaw: float, settle_amcl: bool = True):
        print(f"Teleporting robot to x={x:.3f}, y={y:.3f}, yaw={yaw:.4f}...", flush=True)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        req = (
            f'name: "simple_robot", position: {{x: {x}, y: {y}, z: 0.15}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {sy}, w: {cy}}}'
        )
        subprocess.run(
            [
                "ign", "service", "-s", "/world/proxy_map/set_pose",
                "--reqtype", "ignition.msgs.Pose",
                "--reptype", "ignition.msgs.Boolean",
                "--timeout", "1500",
                "--req", req,
            ],
            check=True,
            stdout=subprocess.DEVNULL,
        )

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = sy
        msg.pose.pose.orientation.w = cy
        msg.pose.covariance[0] = 0.01
        msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.01

        if settle_amcl:
            settled = False
            for attempt in range(5):
                msg.header.stamp = self.get_clock().now().to_msg()
                self.initial_pose_pub.publish(msg)
                t_start = time.time()
                while time.time() - t_start < 2.0:
                    rclpy.spin_once(self, timeout_sec=0.1)
                    if self.current_amcl:
                        ax = self.current_amcl.pose.pose.position.x
                        ay = self.current_amcl.pose.pose.position.y
                        dist = math.hypot(ax - x, ay - y)
                        if dist < 0.30:
                            settled = True
                            print(
                                f"AMCL settled at x={ax:.3f}, y={ay:.3f} (dist={dist:.3f}m, attempt {attempt+1})",
                                flush=True,
                            )
                            break
                if settled:
                    break
        else:
            for _ in range(5):
                msg.header.stamp = self.get_clock().now().to_msg()
                self.initial_pose_pub.publish(msg)
                rclpy.spin_once(self, timeout_sec=0.05)

        self.clear_costmaps()
        self.spin_sim_seconds(0.4, max_wall_s=3.0)

    def send_nav_goal(self, gx: float, gy: float, gyaw: float) -> bool:
        print(f"Sending NavigateToPose goal: ({gx:.2f}, {gy:.2f}, yaw={gyaw:.2f})...", flush=True)
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(gx)
        goal_msg.pose.pose.position.y = float(gy)
        goal_msg.pose.pose.orientation.z = math.sin(gyaw * 0.5)
        goal_msg.pose.pose.orientation.w = math.cos(gyaw * 0.5)

        for attempt in range(5):
            fut = self.nav_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self, fut)
            self.goal_handle = fut.result()
            if self.goal_handle and self.goal_handle.accepted:
                print("Goal ACCEPTED by Nav2.", flush=True)
                tok = self._episode_token
                res_fut = self.goal_handle.get_result_async()
                res_fut.add_done_callback(lambda fut, t=tok: self.goal_result_cb(fut, t))
                return True
            print(f"Goal REJECTED by Nav2 (attempt {attempt+1}/5), retrying...", flush=True)
            self.spin_sim_seconds(0.8, max_wall_s=3.0)
            goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        print("Goal permanently REJECTED by Nav2!", flush=True)
        self.nav_done = True
        self.nav_status = "REJECTED"
        return False

    def goal_result_cb(self, future, token: Optional[int] = None):
        if token is not None and token != self._episode_token:
            return
        res = future.result()
        self.nav_done = True
        if res.status == GoalStatus.STATUS_SUCCEEDED:
            self.nav_status = "SUCCEEDED"
        elif res.status == GoalStatus.STATUS_ABORTED:
            self.nav_status = "ABORTED"
        elif res.status == GoalStatus.STATUS_CANCELED:
            self.nav_status = "CANCELED"
        else:
            self.nav_status = f"STATUS_{res.status}"
        print(f"Navigation goal completed with status: {self.nav_status}", flush=True)

    def record_step(self, now_sim: float):
        if not self.current_robot_state or not self.current_agents:
            return

        rx = self.current_robot_state.position.position.x
        ry = self.current_robot_state.position.position.y
        rvx = self.current_robot_state.velocity.linear.x
        rvy = self.current_robot_state.velocity.linear.y

        amcl_xy = None
        if self.current_amcl is not None:
            amcl_xy = (
                self.current_amcl.pose.pose.position.x,
                self.current_amcl.pose.pose.position.y,
            )

        h_states = {}
        for a in self.current_agents.agents:
            ax = a.position.position.x
            ay = a.position.position.y
            avx = a.velocity.linear.x
            avy = a.velocity.linear.y
            ah = a.yaw
            h_states[a.name] = {
                "pos": (ax, ay),
                "vel": (avx, avy),
                "heading": ah,
            }
            if a.name not in self.raw_human_paths:
                self.raw_human_paths[a.name] = []
            self.raw_human_paths[a.name].append((ax, ay))

        self.samples.append(
            TimeSample(
                t=now_sim,
                robot_pos=(rx, ry),
                robot_vel=(rvx, rvy),
                human_states=h_states,
                amcl_pos=amcl_xy,
            )
        )

    def run_single_episode(
        self,
        scenario: str,
        mode: str,
        run_id: str,
        seed: int = 42,
        jitter: float = 0.0,
        timeout_sec: Optional[float] = None,
        randomize_seed: bool = False,
        reset_agents_in_place: bool = False,
        actuator_enabled: bool = False,
        d_hat: float = 0.0,
        v_hat: float = 0.60,
        per_agent_targets: Optional[Dict[str, Dict[str, float]]] = None,
        preference_reactions_enabled: bool = False,
        hidden_profiles: Optional[Dict[str, Dict[str, Any]]] = None,
        id_channel: Optional[WristbandIdentityChannel] = None,
        memory_lookup: Optional[Dict[str, tuple]] = None,
    ) -> Dict[str, Any]:
        self.cancel_active_goal()
        self.reset_episode_buffers()

        sc_cfg = self.cfg["scenarios"][scenario]
        timeout = float(timeout_sec if timeout_sec is not None else sc_cfg["timeout_sec"])
        sampled = sample_episode_variation(
            self.cfg,
            scenario=scenario,
            seed=seed,
            randomize=randomize_seed,
            explicit_jitter=jitter,
        )
        eff_jitter = sampled["jitter"]
        rx0, ry0, ryaw0 = sampled["robot_start"]
        rgx, rgy, rgyaw = sampled["robot_goal"]

        # Disable environment reactions during robot settling/reset
        self.configure_environment_reactions(enabled=False, seed=seed)

        self.publish_proxemic_targets(
            actuator_enabled=actuator_enabled,
            d_hat=d_hat,
            v_hat=v_hat,
            per_agent=per_agent_targets,
        )

        # Position robot first (so AMCL settling happens before resetting humans to start!)
        if mode == "baseline":
            px, py, pyaw = sampled["baseline_park_pose"]
            self.teleport_robot(px, py, pyaw, settle_amcl=False)
            print(f"Robot parked at ({px}, {py}) for robot-absent baseline run.", flush=True)
        else:
            self.teleport_robot(rx0, ry0, ryaw0, settle_amcl=True)
            if not self.wait_for_nav_ready():
                raise RuntimeError("Nav2 action server not ready")

        # Reset HuNav humans right after robot is settled so human starts fresh at t=0!
        if reset_agents_in_place or randomize_seed or preference_reactions_enabled:
            self.reset_hunav_agents(sampled["humans"])
            self.clear_costmaps()

        if preference_reactions_enabled:
            self.configure_environment_reactions(
                enabled=True,
                seed=seed + 10000,
                hidden_profiles=hidden_profiles,
            )

        encounter_logger = OnlineEncounterLogger(default_context=scenario)
        if id_channel is not None:
            id_channel.reset(seed=seed + 20000)
        last_published_targets: Dict[str, Dict[str, float]] = dict(per_agent_targets or {})

        t_start_sim = self.get_clock().now().nanoseconds / 1e9
        t_start_wall = time.time()
        last_sample_sim = t_start_sim - 0.1
        last_sim_time = t_start_sim
        last_wall_time = t_start_wall

        goal_dispatched = False
        print(
            f"\n=== Starting Episode: {run_id} ({scenario}, mode={mode}, seed={seed}, "
            f"rand={randomize_seed}, jitter={eff_jitter:.2f}s, actuator={actuator_enabled}, "
            f"d_hat={d_hat:.2f}, v_hat={v_hat:.2f}) ===",
            flush=True,
        )

        min_robot_human_dist = float("inf")
        contact_events = 0
        first_encounter_time = None
        first_encounter_pos = None

        while rclpy.ok():
            now_sim = self.get_clock().now().nanoseconds / 1e9
            now_wall = time.time()
            sim_elapsed = now_sim - t_start_sim
            wall_elapsed = now_wall - t_start_wall

            dt_wall = now_wall - last_wall_time
            dt_sim = now_sim - last_sim_time
            if dt_wall > 0.5:
                self.rtf_samples.append(dt_sim / dt_wall)
                last_wall_time = now_wall
                last_sim_time = now_sim

            if mode == "robot_present" and not goal_dispatched and sim_elapsed >= eff_jitter:
                print(f"[Sim {sim_elapsed:.2f}s] Dispatching Nav2 goal...", flush=True)
                self.send_nav_goal(rgx, rgy, rgyaw)
                goal_dispatched = True

            if (now_sim - last_sample_sim) >= 0.1:
                self.record_step(now_sim)
                last_sample_sim = now_sim

                if self.samples:
                    latest_s = self.samples[-1]
                    id_obs_map = {}
                    targets_changed = False
                    if id_channel is not None:
                        for ag_name, hs in latest_s.human_states.items():
                            d_now = compute_distance(latest_s.robot_pos, hs["pos"])
                            obs = id_channel.observe(ag_name, d_now)
                            id_obs_map[ag_name] = obs
                            if actuator_enabled and memory_lookup is not None:
                                dh_res, vh_res, _ = id_channel.resolve_navigation_target(obs, memory_lookup)
                                prev_t = last_published_targets.get(ag_name)
                                if prev_t is None or abs(prev_t["d_hat"] - dh_res) > 1e-3 or abs(prev_t["v_hat"] - vh_res) > 1e-3:
                                    last_published_targets[ag_name] = {"d_hat": dh_res, "v_hat": vh_res}
                                    targets_changed = True
                        if targets_changed:
                            msg_t = String()
                            msg_t.data = json.dumps({
                                "enabled": True,
                                "default_d_hat": float(d_hat),
                                "default_v_hat": float(v_hat),
                                "agents": last_published_targets,
                            })
                            self.targets_pub.publish(msg_t)

                    if mode == "robot_present":
                        encounter_logger.step(
                            t_sim=latest_s.t,
                            robot_pos=latest_s.robot_pos,
                            robot_vel=latest_s.robot_vel,
                            human_states=latest_s.human_states,
                            id_observations=id_obs_map if id_obs_map else None,
                        )

                if self.current_robot_state and self.current_agents:
                    rx = self.current_robot_state.position.position.x
                    ry = self.current_robot_state.position.position.y
                    for a in self.current_agents.agents:
                        ax = a.position.position.x
                        ay = a.position.position.y
                        d = math.hypot(rx - ax, ry - ay)
                        if d < min_robot_human_dist:
                            min_robot_human_dist = d
                        if check_contact(d):
                            contact_events += 1
                        if d < 3.0 and first_encounter_time is None and mode == "robot_present":
                            first_encounter_time = sim_elapsed
                            first_encounter_pos = {"robot": (rx, ry), "human": (ax, ay), "distance": d}

            terminated = False
            term_reason = ""
            if sim_elapsed >= timeout:
                terminated = True
                term_reason = f"TIMEOUT ({timeout}s)"
            elif mode == "robot_present" and self.nav_done:
                terminated = True
                term_reason = f"NAV_DONE ({self.nav_status})"
            elif mode == "baseline":
                all_done = True
                for h_name, h_spec in sampled["humans"].items():
                    pts = self.raw_human_paths.get(h_name, [])
                    if not pts:
                        all_done = False
                        break
                    lx, ly = pts[-1]
                    if h_spec["completion_axis"] == "x" and lx > h_spec["completion_threshold"]:
                        all_done = False
                    elif h_spec["completion_axis"] == "y" and ly < h_spec["completion_threshold"]:
                        all_done = False
                if all_done:
                    terminated = True
                    term_reason = "HUMAN_REACHED_GOAL"

            if terminated:
                print(
                    f"Episode {run_id} finished! Reason: {term_reason} at sim {sim_elapsed:.2f}s "
                    f"(wall {wall_elapsed:.2f}s)",
                    flush=True,
                )
                break

            rclpy.spin_once(self, timeout_sec=0.02)

        encounter_logger.flush_all()
        logged_encounters = [rec.to_dict() for rec in encounter_logger.completed_encounters]
        gt_reaction_audit = self.latest_reaction_audit

        mean_rtf = sum(self.rtf_samples) / len(self.rtf_samples) if self.rtf_samples else 1.0
        min_rtf = min(self.rtf_samples) if self.rtf_samples else 1.0
        git_commit = get_git_commit_hash()

        nav2_meta = {
            "max_vel_x": float(self.cfg["robot"]["max_vel_x_mps"]),
            "actuator_enabled": bool(actuator_enabled),
            "d_hat": float(d_hat if actuator_enabled else 0.0),
            "v_hat": float(v_hat if actuator_enabled else self.cfg["robot"]["max_vel_x_mps"]),
        }

        traj_path = os.path.join(self.output_dir, f"trajectory_{scenario}_{mode}_{run_id}.json")
        traj_data = {
            "scenario": scenario,
            "mode": mode,
            "run_id": run_id,
            "seed": seed,
            "randomized_seed": randomize_seed,
            "sampled_variation": sampled,
            "jitter": eff_jitter,
            "git_commit": git_commit,
            "nav2_params": nav2_meta,
            "sim_duration": sim_elapsed,
            "wall_duration": wall_elapsed,
            "mean_rtf": mean_rtf,
            "min_rtf": min_rtf,
            "min_dist": min_robot_human_dist,
            "contact_events": contact_events,
            "first_encounter": first_encounter_pos,
            "human_paths": self.raw_human_paths,
            "samples": [
                {
                    "t": s.t,
                    "robot_pos": s.robot_pos,
                    "robot_vel": s.robot_vel,
                    "amcl_pos": s.amcl_pos,
                    "human_states": s.human_states,
                }
                for s in self.samples
            ],
        }
        with open(traj_path, "w") as f:
            json.dump(traj_data, f, indent=2)

        if mode == "baseline":
            nom_path_file = os.path.join(self.output_dir, f"nominal_path_{scenario}_{run_id}.json")
            with open(nom_path_file, "w") as f:
                json.dump(self.raw_human_paths, f, indent=2)
            return traj_data

        nom_file = os.path.join(self.output_dir, f"nominal_path_{scenario}_baseline_1.json")
        nom_paths = {}
        if os.path.exists(nom_file):
            with open(nom_file) as f:
                nom_paths = json.load(f)

        summaries = score_episode_all_profiles(
            samples=self.samples,
            nominal_human_paths=nom_paths,
            scenario_name=scenario,
            seed=seed,
            nav2_params=nav2_meta,
            dt_nominal=0.1,
            include_literature=True,
        )

        rx_final = self.current_robot_state.position.position.x if self.current_robot_state else float("nan")
        ry_final = self.current_robot_state.position.position.y if self.current_robot_state else float("nan")
        dist_to_goal = math.hypot(rgx - rx_final, rgy - ry_final) if not math.isnan(rx_final) else float("nan")

        amcl_final = None
        amcl_final_error = None
        if self.current_amcl is not None:
            amcl_final = [
                self.current_amcl.pose.pose.position.x,
                self.current_amcl.pose.pose.position.y,
            ]
            amcl_final_error = math.hypot(amcl_final[0] - rx_final, amcl_final[1] - ry_final)

        h_start_rel = self.samples[0].t - t_start_sim if self.samples else 0.0
        eval_summary_file = os.path.join(self.output_dir, f"evaluation_{scenario}_{run_id}.json")
        summary_dict = {
            "run_id": run_id,
            "scenario": scenario,
            "mode": mode,
            "seed": seed,
            "randomized_seed": randomize_seed,
            "sampled_variation": sampled,
            "jitter": eff_jitter,
            "git_commit": git_commit,
            "nav2_params": nav2_meta,
            "sim_duration": sim_elapsed,
            "wall_duration": wall_elapsed,
            "mean_rtf": mean_rtf,
            "min_rtf": min_rtf,
            "nav2_final_status": self.nav_status,
            "robot_final_pose": [rx_final, ry_final],
            "amcl_final_pose": amcl_final,
            "amcl_final_error_m": amcl_final_error,
            "dist_to_goal": dist_to_goal,
            "min_robot_human_dist": min_robot_human_dist,
            "contact_events": contact_events,
            "first_encounter": first_encounter_pos,
            "human_logging_start_relative": h_start_rel,
            "doorway_interaction": "standoff" if scenario == "doorway" and contact_events == 0 else "pass",
            "online_encounters": logged_encounters,
            "ground_truth_reaction_audit": gt_reaction_audit,
            "profiles": {
                p: {
                    "profile_name": s.profile_name,
                    "total_contact_events": s.total_contact_events,
                    "total_proxemics_violation_time": s.total_proxemics_violation_time,
                    "total_approach_violation_time": s.total_approach_violation_time,
                    "total_angular_violation_time": s.total_angular_violation_time,
                    "any_irregularity_violated": s.any_irregularity_violated,
                    "human_results": {
                        h: {
                            "min_distance": hr.min_distance,
                            "contact_events": hr.contact_events,
                            "proxemics_violation_time": hr.proxemics_violation_time,
                            "max_approach_speed": hr.max_approach_speed,
                            "approach_violation_time": hr.approach_violation_time,
                            "detour_ratio": hr.detour_ratio,
                            "angular_violation_time": hr.angular_violation_time,
                            "max_angular_deviation_deg": hr.max_angular_deviation_deg,
                            "max_lateral_deviation_m": hr.max_lateral_deviation_m,
                            "frontal_interaction_time": hr.frontal_interaction_time,
                            "oblique_interaction_time": hr.oblique_interaction_time,
                            "rear_interaction_time": hr.rear_interaction_time,
                            "bearing_at_min_dist_deg": hr.bearing_at_min_dist_deg,
                            "proxemics_violated": hr.proxemics_violated,
                            "approach_violated": hr.approach_violated,
                            "irregularity_violated": hr.irregularity_violated,
                            "contact_violated": hr.contact_violated,
                            "overall_violated": hr.overall_violated,
                        }
                        for h, hr in s.human_results.items()
                    },
                }
                for p, s in summaries.items()
            },
        }
        with open(eval_summary_file, "w") as f:
            json.dump(summary_dict, f, indent=2)
        print(
            f"Summary [{run_id}]: status={self.nav_status}, min_d={min_robot_human_dist:.3f}m, "
            f"max_v_app={summary_dict['profiles']['lit_stranger']['human_results']['agent1']['max_approach_speed']:.3f}m/s, "
            f"wall={wall_elapsed:.1f}s, commit={git_commit[:8]}",
            flush=True,
        )
        return summary_dict


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", required=True, choices=["corridor", "doorway"])
    parser.add_argument("--mode", required=True, choices=["baseline", "robot_present"])
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--jitter", type=float, default=0.0)
    parser.add_argument("--timeout", type=float, default=None)
    parser.add_argument("--randomize-seed", action="store_true")
    parser.add_argument("--reset-in-place", action="store_true")
    parser.add_argument("--actuator-enabled", action="store_true")
    parser.add_argument("--d-hat", type=float, default=0.0)
    parser.add_argument("--v-hat", type=float, default=0.60)
    parser.add_argument("--output-dir", default="/home/rosdev/gazebo_workspace/evaluation_results")
    args = parser.parse_args()

    os.makedirs(args.output_dir, exist_ok=True)
    rclpy.init()

    runner = ScenarioRunner(output_dir=args.output_dir)
    if not runner.wait_for_initial_topics():
        rclpy.shutdown()
        sys.exit(1)

    runner.run_single_episode(
        scenario=args.scenario,
        mode=args.mode,
        run_id=args.run_id,
        seed=args.seed,
        jitter=args.jitter,
        timeout_sec=args.timeout,
        randomize_seed=args.randomize_seed,
        reset_agents_in_place=args.reset_in_place,
        actuator_enabled=args.actuator_enabled,
        d_hat=args.d_hat,
        v_hat=args.v_hat,
    )
    rclpy.shutdown()


if __name__ == "__main__":
    main()
