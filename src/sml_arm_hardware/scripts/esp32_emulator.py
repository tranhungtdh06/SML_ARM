#!/usr/bin/env python3
"""ESP32-S3 binary/ASCII protocol PTY emulator for hardware-in-the-loop ROS 2 tests."""

import argparse
import math
import os
import pty
import select
import signal
import struct
import sys
import termios
import time

MAGIC = b'SM'
VERSION = 1

MSG_CMD_JOINTS = 0x01
MSG_STATE_JOINTS = 0x02
MSG_HOME = 0x03
MSG_ESTOP = 0x04
MSG_CONFIG_JOINTS = 0x05
MSG_ACK = 0x06

STATUS_HOMED = 1 << 0
STATUS_ENABLED = 1 << 1
STATUS_ESTOP = 1 << 2
STATUS_WATCHDOG = 1 << 5
STATUS_STREAMING = 1 << 6

FMT_CMD = '<2sBBHBB6f6f2fH'
FMT_STATE = '<2sBBHHI6f6f2fH'
FMT_REQ = '<2sBBHBBH'
FMT_CFG = '<2sBBHBB6I6f6f6f6f6fH'
FMT_ACK = '<2sBBHBBH'


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_with_crc(fmt: str, *fields) -> bytes:
    raw = struct.pack(fmt, *fields, 0)
    crc = crc16_ccitt(raw[:-2])
    return raw[:-2] + struct.pack('<H', crc)


def main() -> int:
    parser = argparse.ArgumentParser(description='Emulate ESP32-S3 SML-Arm controller on a PTY.')
    parser.add_argument(
        '--unhomed',
        action='store_true',
        help='Boot in unhomed state (for testing manual homing / set_zero / auto_zero).',
    )
    parser.add_argument(
        '--link',
        default=None,
        help='Optional symlink path to create pointing at the slave PTY (e.g. /tmp/sml_esp32_pty).',
    )
    args = parser.parse_args()

    master_fd, slave_fd = pty.openpty()
    slave_name = os.ttyname(slave_fd)
    attrs = termios.tcgetattr(slave_fd)
    attrs[3] &= ~(termios.ECHO | termios.ICANON)
    termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)

    if args.link:
        try:
            if os.path.islink(args.link) or os.path.exists(args.link):
                os.unlink(args.link)
            os.symlink(slave_name, args.link)
        except OSError as exc:
            print(f'Failed creating symlink {args.link}: {exc}', file=sys.stderr)

    print(f'PTY_SLAVE={slave_name}', flush=True)

    running = True

    def handle_sig(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    pos = [0.0] * 6
    vel = [0.0] * 6
    grip = [0.038, 0.038]
    cmd_pos = [0.0] * 6
    cmd_vel = [0.0] * 6
    max_vel = [math.radians(v) for v in (30.0, 9.0, 35.0, 40.0, 9.0, 9.0)]

    homed = not args.unhomed
    estop = False
    streaming = False
    watchdog_tripped = False
    last_cmd_t = 0.0
    rx_buf = bytearray()
    t0 = time.monotonic()
    last_tick = t0

    def send_state(seq: int) -> None:
        flags = 0
        if homed:
            flags |= STATUS_HOMED
        if not estop:
            flags |= STATUS_ENABLED
        if estop:
            flags |= STATUS_ESTOP
        if watchdog_tripped:
            flags |= STATUS_WATCHDOG
        if streaming:
            flags |= STATUS_STREAMING
        us = int((time.monotonic() - t0) * 1e6) & 0xFFFFFFFF
        pkt = pack_with_crc(
            FMT_STATE, MAGIC, VERSION, MSG_STATE_JOINTS, seq, flags, us, *pos, *vel, *grip
        )
        os.write(master_fd, pkt)

    def send_ack(seq: int, acked_type: int, err: int = 0) -> None:
        pkt = pack_with_crc(FMT_ACK, MAGIC, VERSION, MSG_ACK, seq, acked_type, err)
        os.write(master_fd, pkt)

    try:
        while running:
            rlist, _, _ = select.select([master_fd], [], [], 0.005)
            now = time.monotonic()
            dt = max(0.001, min(0.05, now - last_tick))
            last_tick = now

            if rlist:
                chunk = os.read(master_fd, 512)
                rx_buf.extend(chunk)
                while len(rx_buf) >= 4:
                    idx = rx_buf.find(MAGIC)
                    if idx < 0:
                        rx_buf.clear()
                        break
                    if idx > 0:
                        del rx_buf[:idx]
                    if len(rx_buf) < 4:
                        break
                    if rx_buf[2] != VERSION:
                        del rx_buf[:2]
                        continue
                    mtype = rx_buf[3]
                    flen = {
                        MSG_CMD_JOINTS: struct.calcsize(FMT_CMD),
                        MSG_HOME: struct.calcsize(FMT_REQ),
                        MSG_ESTOP: struct.calcsize(FMT_REQ),
                        MSG_CONFIG_JOINTS: struct.calcsize(FMT_CFG),
                    }.get(mtype, 0)
                    if flen == 0:
                        del rx_buf[:2]
                        continue
                    if len(rx_buf) < flen:
                        break
                    frame = bytes(rx_buf[:flen])
                    del rx_buf[:flen]
                    if crc16_ccitt(frame[:-2]) != struct.unpack('<H', frame[-2:])[0]:
                        continue

                    if mtype == MSG_CMD_JOINTS:
                        fields = struct.unpack(FMT_CMD, frame)
                        seq = fields[3]
                        mask = fields[4]
                        jpos = fields[6:12]
                        jvel = fields[12:18]
                        gpos = fields[18:20]
                        for i in range(6):
                            cmd_pos[i] = jpos[i]
                            cmd_vel[i] = jvel[i]
                        if mask & (1 << 6):
                            grip[0], grip[1] = gpos[0], gpos[1]
                        if (mask & 0x3F) != 0 and not estop:
                            streaming = True
                            last_cmd_t = now
                            watchdog_tripped = False
                        else:
                            streaming = False
                        send_state(seq)
                    elif mtype == MSG_HOME:
                        _, _, _, seq, mask, _action, _ = struct.unpack(FMT_REQ, frame)
                        for i in range(6):
                            if mask & (1 << i):
                                pos[i] = 0.0
                                vel[i] = 0.0
                                cmd_pos[i] = 0.0
                                cmd_vel[i] = 0.0
                        homed = True
                        send_ack(seq, MSG_HOME, 0)
                        send_state(seq)
                    elif mtype == MSG_ESTOP:
                        _, _, _, seq, _mask, action, _ = struct.unpack(FMT_REQ, frame)
                        if action != 0:
                            estop = True
                            streaming = False
                            vel = [0.0] * 6
                        else:
                            estop = False
                            watchdog_tripped = False
                            cmd_pos = list(pos)
                            cmd_vel = [0.0] * 6
                        send_ack(seq, MSG_ESTOP, 0)
                        send_state(seq)
                    elif mtype == MSG_CONFIG_JOINTS:
                        fields = struct.unpack(FMT_CFG, frame)
                        seq = fields[3]
                        for i in range(6):
                            max_vel[i] = max(0.05, fields[30 + i])
                        send_ack(seq, MSG_CONFIG_JOINTS, 0)
                        send_state(seq)

            if streaming and not estop and homed:
                if (now - last_cmd_t) > 0.25:
                    streaming = False
                    watchdog_tripped = True
                    vel = [0.0] * 6
                else:
                    for i in range(6):
                        err = cmd_pos[i] - pos[i]
                        v_des = cmd_vel[i] + 18.0 * err
                        v_des = max(-max_vel[i], min(max_vel[i], v_des))
                        step = v_des * dt
                        if abs(err) <= abs(step) and abs(cmd_vel[i]) < 0.01:
                            pos[i] = cmd_pos[i]
                            vel[i] = 0.0
                        else:
                            pos[i] += step
                            vel[i] = v_des
    finally:
        os.close(slave_fd)
        os.close(master_fd)
        if args.link and os.path.islink(args.link):
            os.unlink(args.link)
    return 0


if __name__ == '__main__':
    sys.exit(main())
