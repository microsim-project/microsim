#!/usr/bin/env python3
"""Run a test firmware on an Arduino Mega 2560 and print what it writes.

Opening the port resets the board, so the test starts from the beginning.
Answers each `?` with `@`, for sleep.c, and ends when the test is done. With
--reset it also has watchdog.c reset the chip: see its source first.
"""

import argparse
import os
import select
import sys
import termios
import time
import tty

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("port", help="such as /dev/ttyACM0")
parser.add_argument("--reset", action="store_true", help="go on with watchdog.c's resets")
parser.add_argument("--timeout", type=float, default=30, help="seconds of silence to give up after")
args = parser.parse_args()

port = os.open(args.port, os.O_RDWR | os.O_NOCTTY)
tty.setraw(port)
settings = termios.tcgetattr(port)
settings[4] = settings[5] = termios.B4800
termios.tcsetattr(port, termios.TCSANOW, settings)
# What was written before the board was reset.
time.sleep(0.2)
termios.tcflush(port, termios.TCIFLUSH)

end, line = "done", ""
while True:
    if not select.select([port], [], [], args.timeout)[0]:
        sys.exit(f"\nnothing for {args.timeout:g} s")
    for char in os.read(port, 64).decode("ascii", "replace"):
        if char == "?":
            os.write(port, b"@")
        elif char != "\r":
            print(char, end="", flush=True)
        line = "" if char == "\n" else line + char.strip()
        if line == end == "done" and args.reset:
            os.write(port, b"r")
            end, line = "end", ""
        elif line == end:
            print()
            sys.exit()
