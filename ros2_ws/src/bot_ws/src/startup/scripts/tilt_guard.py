#!/usr/bin/env python3
"""Stop the robot when it is no longer level.

Relays /cmd_vel to /cmd_vel_safe, the controller's reference (client.launch.py remaps
mecanum_drive_controller's reference_unstamped there), and zeros it while the IMU says the body is
tilted beyond stop_deg (a wheel on a shoe, a cable, a book; or the robot lifted) or while the IMU
is silent. While stopped, only a command that reverses what the robot was doing when it climbed
passes (the escape), so the brain's reaction and Nav2's BackUp recovery can get it off; everything
else becomes a stop. Every source is covered: Nav2 through cmd_vel_shaper, gpt-pet-mcp, teleop and
the bin scripts all publish /cmd_vel. If this node is down the controller gets no reference and
stops within its reference_timeout (0.5 s): it fails safe.

Decisions live in tilt_gate.py (installed next to this file). Parameters come from
config/tilt_guard.yaml and can be changed live:
    ros2 param set /tilt_guard stop_deg 9.0
Status on /tilt_guard/status (std_msgs/String, JSON, latched): stopped, reason, pitch/roll/tilt in
degrees, the climb's command (onset), the escape, how long stopped, how many commands were zeroed.
"""
import json
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tilt_gate import FORWARD_AXES, GateParams, TiltGate, Twist3  # noqa: E402

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from rcl_interfaces.msg import SetParametersResult  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from std_msgs.msg import String  # noqa: E402

LIVE_PARAMS = (
    "stop_deg", "clear_deg", "dwell_s", "hold_s", "clear_s", "filter_tau_s", "level_offset_deg",
    "imu_timeout_s", "escape", "escape_max_speed", "escape_max_turn", "onset_memory_s", "forward_axis",
    "turn_hold_rad_s", "turn_hold_after_s", "turn_hold_max_speed",
)


def _validate(p: GateParams) -> str:
    if not 0.0 < p.clear_deg < p.stop_deg:
        return "need 0 < clear_deg < stop_deg"
    if min(p.dwell_s, p.hold_s, p.clear_s, p.filter_tau_s, p.onset_memory_s, p.turn_hold_after_s) < 0.0:
        return "times must be >= 0"
    if p.turn_hold_rad_s < 0.0 or p.turn_hold_max_speed < 0.0:
        return "turn_hold_rad_s and turn_hold_max_speed must be >= 0 (turn_hold_rad_s 0 reads every sample)"
    if p.imu_timeout_s <= 0.0 or p.escape_max_speed <= 0.0 or p.escape_max_turn <= 0.0:
        return "imu_timeout_s, escape_max_speed and escape_max_turn must be > 0"
    if len(p.level_offset_deg) != 2:
        return "level_offset_deg is [pitch, roll]"
    if p.forward_axis not in FORWARD_AXES:
        return f"forward_axis must be one of {FORWARD_AXES}"
    return ""


class TiltGuard(Node):
    def __init__(self):
        super().__init__("tilt_guard")
        defaults = GateParams()
        for name in LIVE_PARAMS:
            value = getattr(defaults, name)
            self.declare_parameter(name, list(value) if isinstance(value, tuple) else value)
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("cmd_in", "/cmd_vel")
        self.declare_parameter("cmd_out", "/cmd_vel_safe")
        params = self._params({})
        problem = _validate(params)
        if problem:
            raise ValueError(f"tilt_guard parameters: {problem}")
        self.gate = TiltGate(params, time.monotonic())
        self.add_on_set_parameters_callback(self._on_params)

        imu_topic = self.get_parameter("imu_topic").value
        cmd_in = self.get_parameter("cmd_in").value
        cmd_out = self.get_parameter("cmd_out").value
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.pub = self.create_publisher(Twist, cmd_out, best_effort)
        self.status_pub = self.create_publisher(String, "/tilt_guard/status", latched)
        self.create_subscription(Imu, imu_topic, self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Twist, cmd_in, self._on_cmd, best_effort)
        self.create_timer(0.1, self._tick)
        self._published_stopped = None
        self.get_logger().info(
            f"gating {cmd_in} -> {cmd_out} on {imu_topic}: stop above {params.stop_deg} deg for {params.dwell_s} s, "
            f"release below {params.clear_deg} deg, escape {'on' if params.escape else 'off'}, "
            f"IMU timeout {params.imu_timeout_s} s"
        )

    # --- parameters ---

    def _params(self, overrides: dict) -> GateParams:
        values = {}
        for name in LIVE_PARAMS:
            value = overrides.get(name, self.get_parameter(name).value)
            values[name] = tuple(float(v) for v in value) if name == "level_offset_deg" else value
        return GateParams(**values)

    def _on_params(self, params):
        overrides = {p.name: p.value for p in params if p.name in LIVE_PARAMS}
        if not overrides:
            return SetParametersResult(successful=True)
        try:
            candidate = self._params(overrides)
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        problem = _validate(candidate)
        if problem:
            return SetParametersResult(successful=False, reason=problem)
        self.gate.set_params(candidate)
        self.get_logger().info(f"parameters changed: {overrides}")
        return SetParametersResult(successful=True)

    # --- callbacks ---

    def _on_imu(self, msg: Imu):
        a = msg.linear_acceleration
        self.gate.imu(time.monotonic(), a.x, a.y, a.z, msg.angular_velocity.z)
        self._flush()

    def _on_cmd(self, msg: Twist):
        out, _ = self.gate.command(time.monotonic(), Twist3(msg.linear.x, msg.linear.y, msg.angular.z))
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = out.vx, out.vy, out.wz
        self.pub.publish(twist)
        self._flush()

    def _tick(self):
        now = time.monotonic()
        self.gate.check(now)
        self._flush()
        self._publish_status(now)

    def _flush(self):
        if self.gate.events:
            # one logger call per severity: rclpy refuses a call site whose severity changes
            for event in self.gate.events:
                if event.startswith("STOP"):
                    self.get_logger().warning(event)
                else:
                    self.get_logger().info(event)
            self.gate.events.clear()
        if self.gate.stopped != self._published_stopped:
            self._publish_status(time.monotonic())

    def _publish_status(self, now: float):
        msg = String()
        msg.data = json.dumps(self.gate.status(now), separators=(",", ":"))
        self.status_pub.publish(msg)
        self._published_stopped = self.gate.stopped

    def stop(self):
        for _ in range(5):
            self.pub.publish(Twist())


def main():
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    node = TiltGuard()
    stopping = []
    signal.signal(signal.SIGINT, lambda *_: stopping.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(1))
    while rclpy.ok() and not stopping:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
