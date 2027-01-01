#!/usr/bin/env python3
"""Watch the tilt guard and the IMU it reads; record IMU samples for the offline tests.

Prints /tilt_guard/status whenever it changes and once a second, with the raw IMU's pitch/roll/tilt
computed the guard's way (tilt_gate.py), so a reading can be checked against the robot in front of
you. With --record FILE every IMU sample goes to a CSV (t,ax,ay,az,gx,gy,gz; t in seconds from the
first sample, the gyro in rad/s) for python/tests/data/imu/: record one at rest (level.csv), one
lifting the front by hand and setting it down (lift.csv), one driving over a door threshold
(threshold.csv), one driving onto a book (book.csv). The two oldest (level, lift) have no gyro.

Usage: tilt_watch.py [--record FILE] [--seconds N]   (source bin/mac_env.sh or the ROS env first)
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "ros2_ws", "src", "bot_ws", "src", "startup", "scripts"))
from tilt_gate import angles_deg, tilt_deg  # noqa: E402

import rclpy  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from std_msgs.msg import String  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--record", metavar="FILE", help="write t,ax,ay,az rows of every IMU sample here")
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this long (default: until Ctrl-C)")
    parser.add_argument("--imu-topic", default="/imu/data_raw")
    parser.add_argument("--forward-axis", default="y", choices=["x", "y", "-x", "-y"], help="the IMU axis along the robot's forward direction (GPTPet: y)")
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("tilt_watch")
    latest = {"status": None, "imu": None, "samples": 0}
    out = open(args.record, "w", encoding="utf-8") if args.record else None
    if out:
        out.write("t,ax,ay,az,gx,gy,gz\n")
    first = []

    def on_status(msg):
        latest["status"] = msg.data

    def on_imu(msg):
        a, g = msg.linear_acceleration, msg.angular_velocity
        now = time.monotonic()
        if not first:
            first.append(now)
        latest["imu"] = (a.x, a.y, a.z)
        latest["samples"] += 1
        if out:
            out.write(f"{now - first[0]:.4f},{a.x:.5f},{a.y:.5f},{a.z:.5f},{g.x:.5f},{g.y:.5f},{g.z:.5f}\n")

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
    node.create_subscription(String, "/tilt_guard/status", on_status, latched)
    node.create_subscription(Imu, args.imu_topic, on_imu, qos_profile_sensor_data)

    started = time.monotonic()
    shown = None
    next_line = started
    try:
        while rclpy.ok() and (args.seconds <= 0 or time.monotonic() - started < args.seconds):
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            status = latest["status"]
            changed = status != shown and status is not None and (json.loads(status).get("stopped") != (json.loads(shown).get("stopped") if shown else None))
            if now >= next_line or changed:
                next_line = now + 1.0
                shown = status
                raw = ""
                if latest["imu"] is not None:
                    angles = angles_deg(*latest["imu"], args.forward_axis)
                    if angles is not None:
                        raw = f"raw pitch {angles[0]:+5.1f} roll {angles[1]:+5.1f} tilt {tilt_deg(*angles):4.1f} deg ({latest['samples']} samples)"
                guard = "no /tilt_guard/status yet" if status is None else status
                print(f"{now - started:7.1f}s  {raw}\n          guard: {guard}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if out:
            out.close()
            print(f"recorded {latest['samples']} samples to {args.record}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
