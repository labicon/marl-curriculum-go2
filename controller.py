import math
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped, Twist

from .rl_client import RLClient

# PPO-X offset (after swap): 10 cm
X_OFFSET_M = 3.0


def quat_to_euler_xyz(qx, qy, qz, qw):
    # roll (x-axis)
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    # pitch (y-axis)
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    # yaw (z-axis)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class DualGo2RosController(Node):
    def __init__(self):
        super().__init__("dual_go2_controller")

        # ---- Parameters ----
        self.declare_parameter("finot_pose_topic", "/vicon/finot/finot/pose")
        self.declare_parameter("milou_pose_topic", "/vicon/milou/milou/pose")
        self.declare_parameter("finot_cmd_topic", "cmd_vel")
        self.declare_parameter("milou_cmd_topic", "cmd_vel_milou")
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("rl_server_url", "http://127.0.0.1:5005")
        self.declare_parameter("use_rl", True)

        # Be tolerant of short Vicon gaps;  tune these
        self.declare_parameter("stale_timeout_sec", 0.8)
        self.declare_parameter("hold_last_sec", 0.5)

        self.finot_pose_topic = self.get_parameter("finot_pose_topic").value
        self.milou_pose_topic = self.get_parameter("milou_pose_topic").value
        self.finot_cmd_topic = self.get_parameter("finot_cmd_topic").value
        self.milou_cmd_topic = self.get_parameter("milou_cmd_topic").value
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.rl_server_url = self.get_parameter("rl_server_url").value
        self.use_rl = bool(self.get_parameter("use_rl").value)
        self.stale_timeout_sec = float(self.get_parameter("stale_timeout_sec").value)
        self.hold_last_sec = float(self.get_parameter("hold_last_sec").value)

        # ---- RL client ----
        self.rl: Optional[RLClient] = None
        if self.use_rl:
            try:
                # bump HTTP timeout a bit via RLClient (see rl_client.py below)
                self.rl = RLClient(self.rl_server_url, timeout=0.5)
                self.get_logger().info(f"RL server: {self.rl_server_url}")
            except Exception as e:
                self.get_logger().warning(f"RL disabled: failed to init RLClient: {e}")
                self.use_rl = False

        # ---- QoS (typical for vicon) ----
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
        )

        # Reentrant group so timer + subs can run concurrently with the HTTP call
        self.cb_group = ReentrantCallbackGroup()

        # ---- Subscribers ----
        self.sub_finot = self.create_subscription(
            PoseStamped, self.finot_pose_topic, self._finot_cb, qos, callback_group=self.cb_group
        )
        self.sub_milou = self.create_subscription(
            PoseStamped, self.milou_pose_topic, self._milou_cb, qos, callback_group=self.cb_group
        )

        # ---- Publishers ----
        self.pub_finot = self.create_publisher(Twist, self.finot_cmd_topic, 10)
        self.pub_milou = self.create_publisher(Twist, self.milou_cmd_topic, 10)

        # ---- Latest states (pose + local receipt times) ----
        self.finot_pose: Optional[PoseStamped] = None
        self.milou_pose: Optional[PoseStamped] = None
        self.finot_last_cb_ns: Optional[int] = None
        self.milou_last_cb_ns: Optional[int] = None

        # ---- Last non-zero twist + time (for hold-last) ----
        self._last_act = {
            "finot": {"vx": 0.0, "vy": 0.0, "vyaw": 0.0, "t_ns": None},
            "milou": {"vx": 0.0, "vy": 0.0, "vyaw": 0.0, "t_ns": None},
        }

        # ---- Throttle state for logs ----
        self._last_warn_ns = {}
        self._last_info_ns = {}

        # ---- Control loop ----
        self.dt = 1.0 / max(1.0, self.rate_hz)
        self.timer = self.create_timer(self.dt, self._tick, callback_group=self.cb_group)

        self.get_logger().info(
            "DualGo2Controller started:\n"
            f"  finot: pose={self.finot_pose_topic} -> cmd={self.finot_cmd_topic}\n"
            f"  milou: pose={self.milou_pose_topic} -> cmd={self.milou_cmd_topic}\n"
            f"  rate={self.rate_hz} Hz, RL={'ON' if self.use_rl else 'OFF'}\n"
            f"  stale_timeout={self.stale_timeout_sec}s, hold_last={self.hold_last_sec}s"
        )

    # ---- Throttled logging ----
    def _warn_throttle(self, key: str, period_sec: float, msg: str):
        now_ns = self.get_clock().now().nanoseconds
        last_ns = self._last_warn_ns.get(key, 0)
        if now_ns - last_ns >= int(period_sec * 1e9):
            self.get_logger().warning(msg)
            self._last_warn_ns[key] = now_ns

    def _info_throttle(self, key: str, period_sec: float, msg: str):
        now_ns = self.get_clock().now().nanoseconds
        last_ns = self._last_info_ns.get(key, 0)
        if now_ns - last_ns >= int(period_sec * 1e9):
            self.get_logger().info(msg)
            self._last_info_ns[key] = now_ns

    # ---- Callbacks ----
    def _finot_cb(self, msg: PoseStamped):
        self.finot_pose = msg
        self.finot_last_cb_ns = self.get_clock().now().nanoseconds

    def _milou_cb(self, msg: PoseStamped):
        self.milou_pose = msg
        self.milou_last_cb_ns = self.get_clock().now().nanoseconds

    # ---- Control step ----
    def _tick(self):
        now_ns = self.get_clock().now().nanoseconds
        self._update_robot(now_ns, self.finot_pose, self.finot_last_cb_ns, self.pub_finot, name="finot")
        self._update_robot(now_ns, self.milou_pose, self.milou_last_cb_ns, self.pub_milou, name="milou")

    def _update_robot(self, now_ns: int, pose_msg: Optional[PoseStamped],
                      last_cb_ns: Optional[int], pub, name: str):
        # If no pose yet, publish zero
        if pose_msg is None or last_cb_ns is None:
            self._publish_twist(pub, 0.0, 0.0, 0.0)
            return

        # Freshness via local receipt time
        age = (now_ns - last_cb_ns) / 1e9
        if age > self.stale_timeout_sec:
            # Hold-last for a short window to ride out tiny gaps
            last = self._last_act[name]
            if last["t_ns"] is not None and (now_ns - last["t_ns"]) / 1e9 <= self.hold_last_sec:
                self._publish_twist(pub, last["vx"], last["vy"], last["vyaw"])
            else:
                self._warn_throttle(f"stale_{name}", 1.0, f"{name}: pose stale ({age:.2f}s) -> zero twist")
                self._publish_twist(pub, 0.0, 0.0, 0.0)
            return

        # Build observation
        p = pose_msg.pose.position
        q = pose_msg.pose.orientation
        roll, pitch, yaw = quat_to_euler_xyz(q.x, q.y, q.z, q.w)

        # 2 agent id [(0,1):agent1 / (1, 0):agent2] + 3 ego_position + 3 ego_rpy + 3 other_position + 3 other_rpy + 2 gate_center (fixed)
        obs_vec = np.zeros(16, dtype=np.float32) 
        # Axis swap + offset: PPO-x <- Vicon-y + 0.10, PPO-y <- Vicon-x
        ppo_x = p.x + X_OFFSET_M
        ppo_y = p.y
        obs_vec[0:3] = [ppo_x, ppo_y, p.z]
        obs_vec[3:6] = [roll, pitch, yaw]

        vx = vy = vyaw = 0.0
        if self.use_rl and self.rl is not None:
            try:
                act = self.rl.predict(obs_vec)  # shape [act_dim]
                ppo_vx, ppo_vy, ppo_yaw = (list(act) + [0.0, 0.0, 0.0])[:3]

                # Map PPO action → robot twist (your scaling)
                vx   = 0.05 * float(ppo_vy)    # robot x gets PPO-y
                vy   = 0.05 * float(ppo_vx)    # robot y gets PPO-x
                vyaw = 0.05 * float(ppo_yaw)   # yaw rate

                # Safety clamps
                vx   = float(np.clip(vx,   -0.50, 0.50))
                vy   = float(np.clip(vy,   -0.25, 0.25))
                vyaw = float(np.clip(vyaw, -0.60, 0.60))
            except Exception as e:
                self.get_logger().error(f"{name}: RL predict failed: {e}")
                vx = vy = vyaw = 0.0

        # Save for hold-last
        self._last_act[name] = {"vx": vx, "vy": vy, "vyaw": vyaw, "t_ns": now_ns}

        # Optional 1 Hz debug
        self._info_throttle(
            f"dbg_{name}", 1.0,
            f"{name}: age={age:.3f}s, obs[0:6]={obs_vec[0:6].tolist()}, twist=({vx:.3f},{vy:.3f},{vyaw:.3f})"
        )

        # Publish
        self._publish_twist(pub, vx, vy, vyaw)

    @staticmethod
    def _publish_twist(pub, vx, vy, vyaw):
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = vyaw
        pub.publish(msg)


def main():
    rclpy.init()
    node = DualGo2RosController()
    try:
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
