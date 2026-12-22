#!/usr/bin/env python3
"""Drive one wheel at a time at open-loop power (no PID), forward then back, and report every encoder.

This separates a motor fault from an encoder fault in a few seconds: a healthy motor at full power
turns its own encoder (about 55-60 rpm off the floor, less on it) and no other; a motor that does
not turn leaves every encoder near 0; a wheel whose encoder is dead turns (you see or hear it) while
its encoder stays at 0. Run it before `open_loop_check.py`, which compares all four at once.

Run ON the robot with the client launch's ros2_control_node stopped (it owns the serial port).
The 'W' frames keep the firmware's watchdog armed; zeros, open_loop 0 and stop are sent on exit.

Usage: single_wheel_check.py [PWM] [SECONDS]   (PWM 0..255, default 255 for 1.0 s each way)
"""
import statistics
import struct
import sys
import time

import serial

PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5734047665-if00"
MAX_RPM = 76.0  # the firmware's max_rpm: an open-loop target of 76 rpm is PWM 255
PWM = float(sys.argv[1]) if len(sys.argv) > 1 else 255.0
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
NAMES = ["L1", "L2", "R1", "R2"]

ser = serial.Serial(PORT, 115200, timeout=0.02)
time.sleep(2.5)  # the ESP32 resets when the port opens
boot = ser.read(4096).decode(errors="replace")
for line in boot.splitlines():
    if line.startswith(("READY", "ERR")):
        print("esp32 at boot:", line.strip(), flush=True)
buf = bytearray()


def pump(secs, log=None):
    """Read for secs, appending (time, rpms, counts) for every valid 'M' report to log."""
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
                        if log is not None:
                            log.append((time.monotonic(), [v[2 * i] / 100.0 for i in range(4)],
                                        [v[2 * i + 1] for i in range(4)]))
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


def one(m, sign):
    target = sign * PWM / 255.0 * MAX_RPM
    log = []
    t0 = time.monotonic()
    last = 0.0
    while time.monotonic() - t0 < SECS:
        if time.monotonic() - last >= 0.05:
            t = [0.0] * 4
            t[m] = target
            ser.write(w_frame(t))
            last = time.monotonic()
        pump(0.02, log)
    ser.write(w_frame([0.0] * 4))
    pump(0.8)
    if len(log) < 2:
        print(f"  {NAMES[m]} {'fwd ' if sign > 0 else 'back'}: no reports from the ESP32", flush=True)
        return
    steady = [s for s in log if s[0] > t0 + 0.3] or log
    counts = [log[-1][2][i] - log[0][2][i] for i in range(4)]
    rpm = statistics.median(s[1][m] for s in steady)
    others = "  ".join(f"{NAMES[i]} {counts[i]:+6d}" for i in range(4) if i != m)
    print(f"  {NAMES[m]} {'fwd ' if sign > 0 else 'back'} PWM {sign * PWM:+4.0f}: median {rpm:+6.1f} rpm, "
          f"counts {counts[m]:+6d}   (unpowered: {others})", flush=True)


try:
    ser.write(b"set open_loop 1\n")
    pump(0.4)
    print(f"== one wheel at a time, PWM {PWM:.0f} for {SECS} s each way", flush=True)
    for m in range(4):
        one(m, +1)
        one(m, -1)
finally:
    for _ in range(5):
        ser.write(w_frame([0.0] * 4))
        pump(0.05)
    ser.write(b"set open_loop 0\n")
    ser.write(b"stop\n")
    pump(0.4)
    ser.close()
