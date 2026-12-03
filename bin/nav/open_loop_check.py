#!/usr/bin/env python3
"""Drive all four wheels at the same open-loop power (no PID) and compare what each encoder reports.

With the PID bypassed, equal commands give roughly equal wheel speeds on healthy motors, so a wheel
whose encoder reports far fewer counts than the others while the robot drives straight has an
encoder (or encoder wiring) fault, not a motor fault. Phases: forward, pause, back (net ~0 travel).
The 'W' frames keep the firmware's watchdog armed; zeros and open_loop 0 are sent on exit.
Run ON the robot with the client launch's ros2_control_node stopped (it owns the serial port).

Usage: open_loop_check.py [RPM] [SECONDS]   (RPM is the open-loop target: PWM = RPM / max_rpm * 255)
"""
import statistics
import struct
import sys
import time

import serial

PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5734047665-if00"
RPM = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 1.5
NAMES = ["L1 front-left ", "L2 rear-left  ", "R1 front-right", "R2 rear-right "]

ser = serial.Serial(PORT, 115200, timeout=0.02)
time.sleep(2.5)  # the ESP32 resets when the port opens
ser.reset_input_buffer()
buf = bytearray()
latest = {"rpm": [0.0] * 4, "counts": [0] * 4, "t": 0.0}


def pump(secs, log=None):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        buf.extend(ser.read(256))
        while buf:
            if buf[0] == ord("M"):
                if len(buf) < 27:
                    break
                if buf[1] == 24:
                    payload, chk = buf[2:26], buf[26]
                    x = 0
                    for b in payload:
                        x ^= b
                    if x == chk:
                        v = struct.unpack("<" + "hi" * 4, bytes(payload))
                        latest["rpm"] = [v[2 * i] / 100.0 for i in range(4)]
                        latest["counts"] = [v[2 * i + 1] for i in range(4)]
                        latest["t"] = time.monotonic()
                        if log is not None:
                            log.append((latest["t"], list(latest["rpm"]), list(latest["counts"])))
                        del buf[:27]
                        continue
                del buf[:1]
                continue
            nl = buf.find(b"\n")
            if nl == -1:
                if len(buf) > 200:
                    del buf[:1]
                break
            line = bytes(buf[:nl]).decode(errors="replace").strip()
            if line:
                print("  esp32:", line, flush=True)
            del buf[:nl + 1]


def w_frame(targets):
    p = struct.pack("<4h", *[int(round(t * 100)) for t in targets])
    x = 0
    for b in p:
        x ^= b
    return b"W" + p + bytes([x])


def phase(title, sign):
    log = []
    t0 = time.monotonic()
    last = 0.0
    while time.monotonic() - t0 < SECS:
        if time.monotonic() - last >= 0.05:
            ser.write(w_frame([sign * RPM] * 4))
            last = time.monotonic()
        pump(0.02, log)
    ser.write(w_frame([0.0] * 4))
    steady = [s for s in log if s[0] > t0 + 0.5]
    print(f"== {title}: open-loop target {sign * RPM:+.0f} rpm on all four for {SECS} s ({len(steady)} reports in the steady part)")
    if len(log) >= 2:
        c0, c1 = log[0][2], log[-1][2]
        for i in range(4):
            rpms = [s[1][i] for s in steady] or [0.0]
            print(f"  {NAMES[i]}  median {statistics.median(rpms):+7.2f} rpm   min {min(rpms):+7.2f}  max {max(rpms):+7.2f}   counts {c1[i] - c0[i]:+7d}")


try:
    ser.write(b"set open_loop 1\n")
    pump(0.4)
    phase("FORWARD", +1)
    pump(1.0)
    phase("BACK", -1)
finally:
    for _ in range(5):
        ser.write(w_frame([0.0] * 4))
        pump(0.05)
    ser.write(b"set open_loop 0\n")
    ser.write(b"stop\n")
    pump(0.4)
    ser.close()
