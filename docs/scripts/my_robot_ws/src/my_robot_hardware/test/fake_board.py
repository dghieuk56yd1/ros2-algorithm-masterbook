#!/usr/bin/env python3
"""The wheel board without the board: a pseudo serial port with two motors behind it.

    ros2 run my_robot_hardware fake_board.py [/tmp/wheel_board] [--mute-after 5]     # Ctrl+C to unplug it
"""
import math
import os
import pty
import select
import sys
import time
import tty

TICKS, TAU, WATCHDOG = 1320, 0.08, 0.3          # per turn, s, s


def main():
    path = next((a for a in sys.argv[1:] if a.startswith("/")), "/tmp/wheel_board")
    mute = float(sys.argv[sys.argv.index("--mute-after") + 1]) if "--mute-after" in sys.argv else math.inf
    board, computer = pty.openpty()
    tty.setraw(computer)
    if os.path.islink(path):
        os.unlink(path)
    os.symlink(os.ttyname(computer), path)
    print("board at", path, flush=True)
    target, speed, angle = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]
    text, heard, start = b"", -1e9, time.monotonic()
    last = sent = start
    stopped = True
    while True:
        if select.select([board], [], [], 0.005)[0]:
            text += os.read(board, 256)
            *lines, text = text.split(b"\n")
            for line in lines:
                parts = line.split()
                if len(parts) == 3 and parts[0] == b"V":
                    target, heard = [float(p) for p in parts[1:]], time.monotonic()
        now = time.monotonic()
        dt, last = now - last, now
        if now - heard > WATCHDOG:              # the same rule as on a real board: no command, no motion
            if not stopped and any(target):
                print(f"watchdog: silent for {now - heard:.2f} s, wheels off", flush=True)
            target, stopped = [0.0, 0.0], True
        else:
            stopped = False
        for i in (0, 1):
            speed[i] += (target[i] - speed[i]) * (1 - math.exp(-dt / TAU))
            angle[i] += speed[i] * dt
        if now - sent >= 0.02 and now - start < mute:
            sent = now
            os.write(board, "E {} {}\n".format(*(round(a / (2 * math.pi) * TICKS) for a in angle)).encode())


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
