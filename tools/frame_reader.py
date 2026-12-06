#!/usr/bin/env python3
"""Read and compare the three synchronized attitude frames.

Usage:
    python tools/frame_reader.py COM5
    python tools/frame_reader.py capture.bin

The firmware sends one 69-byte group every 10 ms:
    FUSED(0), BMI088(1), LSM6DSV16X(2)

Each frame is 23 bytes, little endian:
    0..1   0x5A 0xA5
    2      channel
    3..18  roll, pitch, wrapped yaw, unwrapped yaw (float32)
    19     status
    20     checksum = sum(bytes 0..19) & 0xff
    21..22 0x0D 0x0A
"""

from __future__ import annotations

import struct
import sys

HEADER = b"\x5a\xa5"
TAIL = b"\x0d\x0a"
FRAME_LEN = 23


def parse_frames(data: bytes):
    """Yield valid frame dictionaries and resynchronise after bad bytes."""
    i = 0
    while True:
        i = data.find(HEADER, i)
        if i < 0 or i + FRAME_LEN > len(data):
            return
        frame = data[i:i + FRAME_LEN]
        if frame[21:23] != TAIL or (sum(frame[:20]) & 0xFF) != frame[20]:
            i += 1
            continue
        roll, pitch, yaw, total = struct.unpack_from("<ffff", frame, 3)
        yield {
            "ch": frame[2], "roll": roll, "pitch": pitch,
            "yaw": yaw, "total": total, "status": frame[19],
        }
        i += FRAME_LEN


def synchronized_sets(frames):
    """Yield only complete FUSED/BMI/LSM groups in wire order.

    A set is discarded as soon as its order is broken. This prevents a stale
    frame from the previous group being paired with two new frames.
    """
    pending = []
    expected = 0
    for frame in frames:
        ch = frame["ch"]
        if not pending:
            if ch == 0:
                pending = [frame]
                expected = 1
            continue
        if ch != expected:
            pending = []
            expected = 0
            if ch == 0:
                pending = [frame]
                expected = 1
            continue
        pending.append(frame)
        expected += 1
        if expected == 3:
            yield tuple(pending)
            pending = []
            expected = 0


def status_text(status, channel):
    parts = []
    if not status & 0x01:
        parts.append("UNCALIBRATED")
    if status & 0x02:
        parts.append("OVERRANGE-DISCARD")
    if channel == 0:
        parts.append("sources={}".format((status >> 2) & 0x03))
        if status & 0x10:
            parts.append("DEGRADED")
    return " ".join(parts) or "ok"


def print_set(group, index):
    fused, bmi, lsm = group
    residual = fused["total"] - 0.5 * (bmi["total"] + lsm["total"])
    lo = min(bmi["total"], lsm["total"])
    hi = max(bmi["total"], lsm["total"])
    outside = fused["total"] < lo or fused["total"] > hi
    print("#{:06d} FUSED r={:8.3f} p={:8.3f} y={:8.3f} total={:10.3f} [{}]".format(
        index, fused["roll"], fused["pitch"], fused["yaw"], fused["total"],
        status_text(fused["status"], 0)))
    print("        BMI   r={:8.3f} p={:8.3f} y={:8.3f} total={:10.3f} [{}]".format(
        bmi["roll"], bmi["pitch"], bmi["yaw"], bmi["total"],
        status_text(bmi["status"], 1)))
    print("        LSM   r={:8.3f} p={:8.3f} y={:8.3f} total={:10.3f} [{}]".format(
        lsm["roll"], lsm["pitch"], lsm["yaw"], lsm["total"],
        status_text(lsm["status"], 2)))
    print("        yaw identity: fused - mean(BMI,LSM) = {: .4f} deg{}".format(
        residual, "  <-- outside input range" if outside else ""))


def read_serial(port_name):
    try:
        import serial
    except ImportError:
        print("needs pyserial: pip install pyserial", file=sys.stderr)
        return 1

    buffer = b""
    index = 0
    with serial.Serial(port_name, 115200, timeout=1) as port:
        print("reading {} at 115200 8N1, Ctrl-C to stop".format(port_name))
        try:
            while True:
                chunk = port.read(4096)
                if not chunk:
                    continue
                buffer += chunk
                if len(buffer) > FRAME_LEN * 32:
                    buffer = buffer[-FRAME_LEN * 8:]
                frames = list(parse_frames(buffer))
                if frames:
                    last = buffer.rfind(TAIL)
                    buffer = buffer[last + len(TAIL):] if last >= 0 else b""
                for group in synchronized_sets(frames):
                    index += 1
                    print_set(group, index)
        except KeyboardInterrupt:
            print()
    return 0


def read_file(path):
    with open(path, "rb") as fh:
        data = fh.read()
    frames = list(parse_frames(data))
    groups = list(synchronized_sets(frames))
    print("{} valid frames, {} synchronized groups from {} bytes".format(
        len(frames), len(groups), len(data)))
    for index, group in enumerate(groups, 1):
        print_set(group, index)
    return 0


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 1
    arg = sys.argv[1]
    if arg.lower().startswith("com") or arg.startswith("/dev/"):
        return read_serial(arg)
    return read_file(arg)


if __name__ == "__main__":
    sys.exit(main())
