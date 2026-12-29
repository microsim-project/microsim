#!/usr/bin/env python3
"""Run usb-measure.c on an ATmega32U4 board with the Arduino boot loader.

  backup DIR   save the board's flash and EEPROM in DIR
  flash HEX    upload HEX
  measure [N]  run the measurements, or those named, and print them. Needs root on Linux, as it
               suspends the board's USB port
  restore DIR  upload the sketch that `backup` saved, and its EEPROM

It finds the board by its USB identifiers. If it does not find the boot loader,
connect RST to GND for a moment, twice in a row on some boards.
"""

import argparse
import ctypes
import fcntl
import glob
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import termios
import time

MEASURE = [("1209", "0001")]
# The boot loader and the sketches of a Leonardo, a Micro and SparkFun's Pro
# Micro at 5 V.
LOADERS = [("2341", "0036"), ("2341", "0037"), ("2a03", "0036"), ("2a03", "0037"), ("1b4f", "9205")]
SKETCHES = [("2341", "8036"), ("2341", "8037"), ("2a03", "8036"), ("2a03", "8037"), ("1b4f", "9206")]
LOADER_START = 0x7000

NAMES = {
    1: "signature row",
    2: "registers with FRZCLK set",
    3: "KILLBK",
    4: "UEDATX read early",
    5: "USBSTA and USBINT with the VBUS pad off",
    16: "the host resumes",
    17: "RMWKUP with SUSPI set",
    18: "RMWKUP with SUSPI cleared",
    19: "RMWKUP after Arduino's USB_ClockEnable",
    20: "RMWKUP with FRZCLK set",
    21: "power-down until the host resumes",
    22: "power-down until the watchdog, still suspended",
    23: "RMWKUP without a suspend",
    24: "power-down with the PLL stopped, until the host resumes",
    25: "power-down with FRZCLK set and the PLL on, until the host resumes",
    26: "power-down with FRZCLK clear and the PLL stopped, until the host resumes",
    27: "RMWKUP before a suspend",
}


def read(path):
    try:
        with open(path) as file:
            return file.read().strip()
    except OSError:
        return None


def write(path, text):
    with open(path, "w") as file:
        file.write(text)


def find(identifiers):
    """The sysfs directory of the one device with one of the identifiers."""
    found = []
    for path in glob.glob("/sys/bus/usb/devices/*/idVendor"):
        directory = os.path.dirname(path)
        if (read(path), read(directory + "/idProduct")) in identifiers:
            found.append(directory)
    if len(found) > 1:
        sys.exit(f"more than one such board is attached: {', '.join(found)}")
    return found[0] if found else None


def find_within(identifiers, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if directory := find(identifiers):
            return directory
        time.sleep(0.05)
    return None


def port_of(directory):
    """The serial port of a device, once it can be opened."""
    end = time.monotonic() + 5
    while time.monotonic() < end:
        for path in glob.glob(directory + "/*/tty/tty*"):
            port = "/dev/" + os.path.basename(path)
            if os.access(port, os.R_OK | os.W_OK):
                return port
        time.sleep(0.05)
    sys.exit(f"no serial port of {directory} that this user may open")


# struct usbdevfs_ctrltransfer and USBDEVFS_CONTROL of linux/usbdevice_fs.h.
CONTROL = struct.Struct("@BBHHHIP")
USBDEVFS_CONTROL = 3 << 30 | CONTROL.size << 16 | ord("U") << 8


def control(directory, kind, request, value=0, data=b"", length=0):
    """A control transfer. The device is open only for as long as it takes, as
    an open device is not suspended."""
    node = "/dev/bus/usb/%03d/%03d" % (int(read(directory + "/busnum")), int(read(directory + "/devnum")))
    size = length or len(data)
    buffer = ctypes.create_string_buffer(data, max(size, 1))
    # Of a mutable argument, ioctl returns the kernel's count.
    transfer = bytearray(CONTROL.pack(kind, request, value, 0, size, 1000, ctypes.addressof(buffer)))
    device = os.open(node, os.O_RDWR)
    try:
        count = fcntl.ioctl(device, USBDEVFS_CONTROL, transfer)
    finally:
        os.close(device)
    return buffer.raw[:count]


def loader_port():
    """Start the boot loader, and return its port."""
    if directory := find(LOADERS):
        return port_of(directory)
    if directory := find(MEASURE):
        try:
            control(directory, 0x40, 4)
        except PermissionError:
            print("Connect RST to GND for a moment, or run this as root.")
        except OSError:
            pass  # The board may be gone before the request's status stage.
    elif directory := find(SKETCHES):
        # Closing the port at 1200 Bd starts the boot loader.
        port = os.open(port_of(directory), os.O_RDWR | os.O_NOCTTY)
        settings = termios.tcgetattr(port)
        settings[2] |= termios.HUPCL
        settings[4] = settings[5] = termios.B1200
        termios.tcsetattr(port, termios.TCSANOW, settings)
        os.close(port)
    else:
        print("No known board is attached. Connect RST to GND for a moment.")
    directory = find_within(LOADERS, 30)
    if not directory:
        sys.exit("the boot loader has not started")
    return port_of(directory)


def avrdude(*operations):
    command = ["avrdude", "-p", "atmega32u4", "-c", "avr109", "-P", loader_port()]
    for operation in operations:
        command += ["-U", operation]
    subprocess.run(command, check=True)
    # The boot loader starts the sketch, and leaves the bus as it does.
    end = time.monotonic() + 10
    while find(LOADERS) and time.monotonic() < end:
        time.sleep(0.05)


def backup(directory):
    flash, eeprom = directory + "/flash.bin", directory + "/eeprom.bin"
    if os.path.exists(flash) or os.path.exists(eeprom):
        sys.exit(f"{directory} has a backup already")
    os.makedirs(directory, exist_ok=True)
    avrdude(f"flash:r:{flash}:r", f"eeprom:r:{eeprom}:r")
    print("flash:", os.path.getsize(flash), "bytes, EEPROM:", os.path.getsize(eeprom), "bytes")


def restore(directory):
    with open(directory + "/flash.bin", "rb") as file:
        sketch = file.read()[:LOADER_START].rstrip(b"\xff")
    with tempfile.TemporaryDirectory() as temporary:
        path = temporary + "/sketch.bin"
        with open(path, "wb") as file:
            file.write(sketch + b"\xff" * (len(sketch) % 2))
        avrdude(f"flash:w:{path}:r", f"eeprom:w:{directory}/eeprom.bin:r")


def board():
    directory = find_within(MEASURE, 20)
    if not directory:
        sys.exit("the measuring firmware is not on the bus. Flash it, or reconnect the board")
    # The kernel may still be configuring it.
    end = time.monotonic() + 3
    while read(directory + "/bConfigurationValue") != "1" and time.monotonic() < end:
        time.sleep(0.05)
    return directory


def results():
    """Read the results, which a reset of the bus does not clear."""
    for _ in range(5):
        try:
            return control(board(), 0xC0, 2, length=1024)
        except OSError as error:
            print("  reading the results:", error)
            time.sleep(1)
    print("  the board does not answer")
    return b""


def log_print(data):
    print("        ms step UDINT UDCON PLLCSR USBCON")
    for time_, high, mark, *registers in struct.iter_unpack("<HBBBBBB", data):
        at = (high << 16 | time_) * 0.004
        print("%10.3f %4d    %02x    %02x     %02x     %02x" % (at, mark, *registers))


def suspend_measure(n):
    directory = board()
    number = read(directory + "/devnum")
    power = directory + "/power/"
    write(power + "autosuspend_delay_ms", "1000")
    control(directory, 0x40, 1, n)
    write(power + "control", "auto")
    began = time.monotonic()
    last, resumed = None, False
    while time.monotonic() - began < 5:
        state = read(power + "runtime_status")
        if state != last:
            print("  %7.1f ms: the host has the board %s" % ((time.monotonic() - began) * 1e3, state))
            if state == "suspended":
                suspended_at = time.monotonic()
            elif last == "suspended":
                break
            last = state
        if last == "suspended" and time.monotonic() - suspended_at > 0.8:
            print("  %7.1f ms: the host resumes" % ((time.monotonic() - began) * 1e3))
            resumed = True
            break
        time.sleep(0.001)
    try:
        write(power + "control", "on")
    except OSError as error:
        print("  the board has left the bus:", error)
    # Until a board that has lost the host attaches anew.
    time.sleep(8 if n in (21, 22, 24, 25, 26) else 0.5)
    log = results()
    after = read(board() + "/devnum")
    if resumed:
        print("  the host woke the board")
    if after != number:
        print(f"  the host enumerated the board anew: device {number} is now {after}")
    log_print(log)


def measure(numbers):
    if os.geteuid():
        sys.exit("measure needs root, to suspend the board's USB port")
    print("Linux", os.uname().release, "bcdDevice", read(board() + "/bcdDevice"))
    for n in numbers or [1, 2, 3, 4, 5, 16, 17, 18, 19, 20, 24, 25, 26, 22, 21, 27, 23]:
        if n < 4 or n == 5:
            control(board(), 0x40, 1, n)
            time.sleep(0.05)
            print(f"\n{n}: {NAMES[n]}\n  {results().hex(' ')}")
        elif n == 4:
            control(board(), 0x40, 3, data=bytes(range(0xA1, 0xA8)))
            print(f"\n{n}: {NAMES[n]}\n  {results().hex(' ')}")
        elif n == 23:
            print(f"\n{n}: {NAMES[n]}")
            control(board(), 0x40, 1, n)
            time.sleep(1)
            log_print(results())
        else:
            for again in range(2):
                print(f"\n{n}: {NAMES[n]}, run {again + 1}", flush=True)
                suspend_measure(n)


parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
commands = parser.add_subparsers(dest="command", required=True)
for name, argument in [("backup", "directory"), ("flash", "hex"), ("restore", "directory")]:
    commands.add_parser(name).add_argument(argument)
commands.add_parser("measure").add_argument("numbers", nargs="*", type=int, choices=list(NAMES), metavar="N")
args = parser.parse_args()
if args.command != "measure" and not shutil.which("avrdude"):
    sys.exit("avrdude is not installed")
if args.command == "backup":
    backup(args.directory)
elif args.command == "flash":
    avrdude(f"flash:w:{args.hex}:i")
elif args.command == "restore":
    restore(args.directory)
else:
    measure(args.numbers)
