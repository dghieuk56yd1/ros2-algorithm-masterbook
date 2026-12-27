#!/usr/bin/env python3
"""CAN for two wheel drivers: bytes, bus load, who wins the bus. Needs no hardware and no ROS.

    python3 docs/scripts/can_lab.py
"""
import struct
from dataclasses import dataclass

COMMAND, STATUS, HEARTBEAT = 0x100, 0x180, 0x700            # the smaller the number, the higher the priority


# --8<-- [start:frame]
def pack_command(speed, counter, enable=True):
    """speed [rad/s] -> 4 bytes: int16 in 0.01 rad/s, a counter, flags. Little endian, as most drivers want."""
    raw = max(-32768, min(32767, round(speed * 100)))       # saturate: a wrapped number would reverse the wheel
    return struct.pack("<hBB", raw, counter & 0xFF, 1 if enable else 0)


def unpack_command(data):
    raw, counter, flags = struct.unpack("<hBB", data)
    return raw / 100, counter, bool(flags & 1)
# --8<-- [end:frame]


# --8<-- [start:load]
def worst_bits(n):
    """Bits of a standard frame (11-bit id) with n data bytes, spacing and worst-case stuffing included."""
    return 47 + 8 * n + (34 + 8 * n - 1) // 4


def bus_load(rows, bitrate):
    """rows: (frames per second, data bytes). Returns the used share of the bus."""
    return sum(rate * worst_bits(n) for rate, n in rows) / bitrate
# --8<-- [end:load]


# --8<-- [start:arbitrate]
def arbitrate(ids):
    """Bit by bit, a node that sends 1 and reads 0 lets go. The one that is left never noticed the others."""
    left = list(ids)
    for bit in range(10, -1, -1):
        wire = min(i >> bit & 1 for i in left)              # 0 is dominant
        left = [i for i in left if i >> bit & 1 == wire]
    return left[0]
# --8<-- [end:arbitrate]


# --8<-- [start:driver]
@dataclass
class Driver:
    """What a motor driver must do with what it hears, or does not hear."""
    timeout: float = 0.1            # s
    target: float = 0.0
    heard: float = -1e9
    counter: int = -1

    def on_frame(self, data, now):
        speed, counter, enable = unpack_command(data)
        if counter == self.counter:                         # the sender hangs and repeats its last frame
            return
        self.target, self.counter, self.heard = speed if enable else 0.0, counter, now

    def speed(self, now):
        return self.target if now - self.heard <= self.timeout else 0.0
# --8<-- [end:driver]


def main():
    data = pack_command(-5.45, 7)
    print("-5.45 rad/s ->", data.hex(" "), "->", unpack_command(data))
    for n in (0, 4, 8):
        print(f"{n} bytes: {worst_bits(n)} bits, {1e6 * worst_bits(n) / 500e3:.0f} us at 500 kbit/s")
    rows = [(100, 4)] * 2 + [(100, 8)] * 2 + [(10, 8)] + [(10, 1)] * 3      # commands, encoders, battery, heartbeats
    for rate in (125e3, 500e3, 1e6):
        print(f"{rate / 1e3:.0f} kbit/s: {100 * bus_load(rows, rate):.1f} % busy")
    print("arbitration:", hex(arbitrate([0x701, 0x181, 0x101, 0x102])))


if __name__ == "__main__":
    main()
