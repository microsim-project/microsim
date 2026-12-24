#!/usr/bin/env python3
"""Print the nets of the Raspberry Pi Pico's schematic, from the lines and the
texts of its PDF: a line per net, with its names and the pins on it.

usage: pdftocairo -svg RPI-PICO-R3-PUBLIC-SCHEMATIC.pdf pico.svg
       pdftotext -bbox RPI-PICO-R3-PUBLIC-SCHEMATIC.pdf pico.html
       python3 -I nets.py pico.svg pico.html > raspberry-pi-pico-r3.nets

The pins of a resistor and a capacitor have no numbers in the schematic, and those
of an inductor and a diode are not read. Here the upper one is `a` and the lower one `b`, or the left one and the right one.
"""

import html
import re
import sys
from collections import defaultdict

WIRE = "rgb(50.195312%, 0%, 25.097656%)"
RED = "rgb(100%, 0%, 0%)"  # pins, and the symbols of supplies
BLUE = "rgb(0%, 0%, 100%)"  # the bodies of components
NEAR = 1.0  # points


def close(p, q):
    return abs(p[0] - q[0]) < NEAR and abs(p[1] - q[1]) < NEAR


def on(p, line):
    """Whether the point is on a line, which goes along or across the page."""
    (x0, y0), (x1, y1) = line
    return x0 - NEAR < p[0] < x1 + NEAR and y0 - NEAR < p[1] < y1 + NEAR


def read(svg):
    """The lines and the closed shapes by their colours."""
    lines, shapes = defaultdict(set), defaultdict(list)
    for path in re.findall(r"<path [^>]*/>", svg):
        color, matrix = re.search(r'stroke="(rgb[^"]*)"', path), re.search(r"matrix\(([^)]*)\)", path)
        if not color or not matrix:
            continue
        a, _, _, d, e, f = map(float, matrix[1].split(","))
        points = re.findall(r"[ML] ([\d.-]+) ([\d.-]+)", re.search(r' d="([^"]*)"', path)[1])
        points = [(a * float(x) + e, d * float(y) + f) for x, y in points]
        if len(points) == 2 and not close(*points):
            lines[color[1]].add(tuple(sorted((round(x, 1), round(y, 1)) for x, y in points)))
        elif len(points) > 2:
            xs, ys = zip(*points)
            shapes[color[1]].append((min(xs), min(ys), max(xs), max(ys)))
    return lines, shapes


def length(line):
    return line[1][0] - line[0][0] + line[1][1] - line[0][1]


svg, texts = (open(path, encoding="utf-8").read() for path in sys.argv[1:3])
lines, shapes = read(svg)
words = [
    (*map(float, word[:4]), html.unescape(word[4]))
    for word in re.findall(r'<word xMin="(.*?)" yMin="(.*?)" xMax="(.*?)" yMax="(.*?)">(.*?)</word>', texts)
]
wires = sorted(lines[WIRE])

# Wires are connected where one ends on another. Where they only cross, they are not.
towards = list(range(len(wires)))


def root(i):
    while towards[i] != i:
        i = towards[i]
    return i


for i, wire in enumerate(wires):
    for j, other in enumerate(wires):
        if any(on(end, other) for end in wire):
            towards[root(i)] = root(j)


def net(point):
    found = {root(i) for i, wire in enumerate(wires) if on(point, wire)}
    assert len(found) <= 1, point
    return found.pop() if found else None


names, pins = defaultdict(set), defaultdict(set)

# The label of a net is right above its wire, or right left of it if it is turned.
for x0, y0, x1, y1, word in words:
    if not re.fullmatch(r"GPIO\w+|QSPI_\w+|USB_\w+|ADC_\w+|3V3_EN|X\w+|SW\w+|RUN|AGND", word):
        continue
    for i, wire in enumerate(wires):
        (wx0, wy0), (wx1, wy1) = wire
        level = wy1 == wy0 and abs(wy0 - y1) < 2.5 and wx0 - NEAR < (x0 + x1) / 2 < wx1 + NEAR
        upright = wx1 == wx0 and abs(wx0 - x1) < 2.5 and wy0 - NEAR < (y0 + y1) / 2 < wy1 + NEAR
        if level and x1 - x0 > y1 - y0 or upright and y1 - y0 > x1 - x0:
            names[root(i)].add(word)

# The symbol of a supply is a bar below its name, with a line down to the wire.
# That of ground is three bars, each shorter than the one above.
bars = [line for line in lines[RED] if line[0][1] == line[1][1]]
for bar in bars:
    middle = ((bar[0][0] + bar[1][0]) / 2, bar[0][1])
    below = [b for b in bars if abs(b[0][1] - bar[0][1] - 2.1) < 0.3 and abs(b[0][0] + b[1][0] - 2 * middle[0]) < 1]
    if abs(length(bar) - 14.4) < 0.5 and any(abs(length(b) - 10) < 0.5 for b in below):
        if (at := net(middle)) is not None:
            names[at].add("GND")
for x0, y0, x1, y1, word in words:
    if word in ("VBUS", "VSYS", "3V3", "1V1"):
        for line in lines[RED]:
            if line[0][0] == line[1][0] and x0 < line[0][0] < x1 and 0 < line[0][1] - y1 + 4 < 8:
                if (at := net(line[1])) is not None:
                    names[at].add(word)


def reference(box, pattern):
    """The reference that is nearest to a box."""
    x0, y0, x1, y1 = box
    away = lambda w: max(x0 - w[2], w[0] - x1, 0) + max(y0 - w[3], w[1] - y1, 0)
    return min((word for word in words if re.fullmatch(pattern, word[4])), key=away)[4]


stubs = [line for line in lines[RED] if abs(length(line) - 21.6) < 0.3 or abs(length(line) - 7.2) < 0.3]
chips = [box for box in shapes[BLUE] if box[2] - box[0] > 15 and box[3] - box[1] > 25]
for stub in stubs:
    # A pin with a number, at the edge of a component's box.
    for box in chips:
        for inner, outer in (stub, stub[::-1]):
            x0, y0, x1, y1 = box
            edge = on(inner, ((x0, y0), (x1, y1))) and not on(outer, ((x0, y0), (x1, y1)))
            if not edge:
                continue
            (sx0, sy0), (sx1, sy1) = stub
            beside = [w for w in words if re.fullmatch(r"\d+", w[4]) and sx0 - 8 < (w[0] + w[2]) / 2 < sx1 + 1
                      and sy0 - 8 < (w[1] + w[3]) / 2 < sy1 + 1]
            if len(beside) == 1 and (at := net(outer)) is not None:
                pins[at].add(f"{reference(box, r'(U|J|X|D|SW)[0-9]+')}.{beside[0][4]}")
    # The upper or left pin of a resistor or a capacitor, whose other pin is in line.
    for other in stubs:
        along = 0 if stub[0][1] == stub[1][1] else 1
        if stub[0][1 - along] != other[0][1 - along] or other[0][1 - along] != other[1][1 - along]:
            continue
        gap = round(other[0][along] - stub[1][along], 1)
        if not (abs(length(stub) - 7.2) < 0.3 and abs(length(other) - 7.2) < 0.3 and gap in (7.1, 7.2, 7.3, 21.5, 21.6, 21.7)):
            continue
        ref = reference((*stub[1], *other[0]), r"[RLD]\d+" if gap > 10 else r"C\d+")
        for end, outer in (("a", stub[0]), ("b", other[1])):
            if (at := net(outer)) is not None:
                pins[at].add(f"{ref}.{end}")

# Nets of one name are one net.
merged = {}
for at in sorted(set(names) | set(pins)):
    found = [m for m in merged if names[at] & set(m)]
    all_names, all_pins = set(names[at]), set(pins[at])
    for m in found:
        all_names |= set(m)
        all_pins |= merged.pop(m)
    merged[tuple(sorted(all_names)) or (f"N{at}",)] = all_pins
for name, on_it in sorted(merged.items()):
    print("=".join(name), *sorted(on_it))
