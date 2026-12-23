#!/usr/bin/env python3
"""Fake robot firmware, to test robot_hardware, the controllers and MoveIt without the Arduino.

It speaks the protocol of arduino_code/robot_firmware on a pseudo-terminal and
follows the setpoints with the same law as the firmware (setpoint velocity +
KP * position error, with speed and acceleration limits), in joint space.

    ros2 run robot_hardware fake_firmware.py --link /tmp/ttyROBOT
    ros2 launch prog_robot real_robot.launch.py serial_port:=/tmp/ttyROBOT

--log FILE writes every setpoint received and every state sent, as CSV.
--hand-move: while the motors are released, J1 and J2 turn slowly, as if moved by hand.
--dead-encoder N: encoder N (1..5) never answers (error 2 in MSG_ENCODERS).
"""
import argparse
import math
import os
import select
import struct
import sys
import time
import tty

SYNC0, SYNC1 = 0xAA, 0x55
MSG_SETPOINT, MSG_ENABLE, MSG_SET_POSITION = 0x01, 0x02, 0x03
MSG_STATE, MSG_ENCODERS, MSG_LOG = 0x81, 0x82, 0x83
FLAG_ENABLED, FLAG_WATCHDOG, FLAG_SATURATED = 0x01, 0x02, 0x04

KP_POS = 10.0
WATCHDOG_S = 0.2
MAX_EXTRAPOLATION_S = 0.05
MAX_VEL = 2.0    # rad/s, per joint
MAX_ACC = 20.0   # rad/s^2


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def frame(msg_type, payload):
    body = bytes([msg_type, len(payload)]) + payload
    return bytes([SYNC0, SYNC1]) + body + bytes([crc8(body)])


class Parser:
    def __init__(self):
        self.state, self.buf = 0, bytearray()

    def feed(self, data):
        """Yield (type, payload) for every valid frame in data."""
        for b in data:
            if self.state == 0:
                self.state = 1 if b == SYNC0 else 0
            elif self.state == 1:
                self.state = 2 if b == SYNC1 else (1 if b == SYNC0 else 0)
            elif self.state == 2:
                self.buf = bytearray([b])
                self.state = 3
            elif self.state == 3:
                self.buf.append(b)
                self.state = 0 if b > 64 else (4 if b > 0 else 5)
            elif self.state == 4:
                self.buf.append(b)
                if len(self.buf) == 2 + self.buf[1]:
                    self.state = 5
            else:
                self.state = 0
                if b == crc8(self.buf):
                    yield self.buf[0], bytes(self.buf[2:])


class FakeRobot:
    def __init__(self, out, log, hand_move=False, dead_encoder=0):
        self.out, self.log = out, log
        self.hand_move, self.dead_encoder = hand_move, dead_encoder
        self.pos = [0.0] * 6
        self.vel = [0.0] * 6
        self.enabled = True
        self.sp_pos, self.sp_vel = [0.0] * 6, [0.0] * 6
        self.sp_time, self.have_sp = 0.0, False
        self.saturated = False
        self.gripper = float("nan")

    def send(self, msg_type, payload):
        self.out(frame(msg_type, payload))

    def send_log(self, level, text):
        self.send(MSG_LOG, bytes([level]) + text.encode()[:63])

    def handle(self, msg_type, p, now):
        if msg_type == MSG_SETPOINT and len(p) == 52:
            v = struct.unpack("<13f", p)
            if all(math.isfinite(x) for x in v[:12]):
                self.sp_pos, self.sp_vel = list(v[:6]), list(v[6:12])
                self.sp_time, self.have_sp = now, True
                if math.isfinite(v[12]):
                    self.gripper = v[12]
                if self.log:
                    self.log.write("setpoint,%.6f,%s,%s\n" % (
                        now, ",".join("%.6f" % x for x in v[:12]), "%.4f" % v[12]))
        elif msg_type == MSG_ENABLE and len(p) == 1:
            self.enabled = p[0] != 0
            self.vel = [0.0] * 6
            self.have_sp = False
            self.send_log(0, "Motors powered" if self.enabled else "Motors released")
        elif msg_type == MSG_SET_POSITION and len(p) == 24:
            self.pos = list(struct.unpack("<6f", p))
            self.have_sp = False

    def control(self, dt, now):
        if not self.enabled:
            if self.hand_move:  # someone moves the released arm (seen by the encoders)
                self.pos[0] += 0.3 * dt
                self.pos[1] -= 0.15 * dt
            return
        age = now - self.sp_time
        fresh = self.have_sp and age < WATCHDOG_S
        ext = min(age, MAX_EXTRAPOLATION_S)
        for j in range(6):
            want = 0.0
            if fresh:
                target = self.sp_pos[j] + self.sp_vel[j] * ext
                want = self.sp_vel[j] + KP_POS * (target - self.pos[j])
            if abs(want) > MAX_VEL:
                want = math.copysign(MAX_VEL, want)
                self.saturated = True
            dv = MAX_ACC * dt
            want = max(self.vel[j] - dv, min(self.vel[j] + dv, want))
            self.vel[j] = want
            self.pos[j] += want * dt

    def send_state(self, now):
        flags = FLAG_ENABLED if self.enabled else 0
        if self.enabled and self.have_sp and now - self.sp_time >= WATCHDOG_S:
            flags |= FLAG_WATCHDOG
        if self.saturated:
            flags |= FLAG_SATURATED
        self.saturated = False
        self.send(MSG_STATE, struct.pack("<12fB", *self.pos, *self.vel, flags))
        if self.log:
            self.log.write("state,%.6f,%s,%d\n" % (now, ",".join("%.6f" % x for x in self.pos + self.vel), flags))

    def send_encoders(self):
        errors = [2 if i + 1 == self.dead_encoder else 0 for i in range(5)]
        self.send(MSG_ENCODERS, struct.pack("<5f5B", *self.pos[:5], *errors))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--link", default="/tmp/ttyROBOT", help="symlink to create to the pseudo-terminal")
    parser.add_argument("--log", help="CSV file of the setpoints received and states sent")
    parser.add_argument("--hand-move", action="store_true", help="move J1 and J2 while released")
    parser.add_argument("--dead-encoder", type=int, default=0, help="encoder (1..5) that never answers")
    args = parser.parse_args()

    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    if os.path.lexists(args.link):
        os.remove(args.link)
    os.symlink(os.ttyname(slave), args.link)
    print("Fake robot firmware on %s -> %s" % (args.link, os.ttyname(slave)), flush=True)

    log = open(args.log, "w") if args.log else None
    out_buffer = bytearray()
    robot = FakeRobot(out_buffer.extend, log, args.hand_move, args.dead_encoder)
    frames = Parser()
    robot.send_log(0, "robot_firmware ready (fake)")

    start = time.monotonic()
    last_control = last_state = last_encoders = start
    try:
        while True:
            readable, _, _ = select.select([master], [], [], 0.001)
            now = time.monotonic()
            if readable:
                try:
                    data = os.read(master, 4096)
                except OSError:
                    data = b""
                for msg_type, payload in frames.feed(data):
                    robot.handle(msg_type, payload, now - start)
            if now - last_control >= 0.002:
                robot.control(now - last_control, now - start)
                last_control = now
            if now - last_state >= 0.010:
                last_state += 0.010
                robot.send_state(now - start)
            if now - last_encoders >= 0.040:
                last_encoders += 0.040
                robot.send_encoders()
            if out_buffer:
                try:
                    n = os.write(master, out_buffer)
                    del out_buffer[:n]
                except BlockingIOError:
                    pass
                if len(out_buffer) > 65536:  # nobody reading: drop
                    out_buffer.clear()
    except KeyboardInterrupt:
        pass
    finally:
        if log:
            log.close()
        if os.path.islink(args.link):
            os.remove(args.link)


if __name__ == "__main__":
    sys.exit(main())
