#!/usr/bin/env python3
"""Print the nets of an EAGLE schematic: a line per net, with its name and the
pads on it, each with the name of its pin.

usage: python3 -I nets.py UNO-TH_Rev3e.sch > uno-th-rev3e.nets
"""

import sys
import xml.etree.ElementTree as ElementTree
from collections import defaultdict

schematic = ElementTree.parse(sys.argv[1]).getroot().find(".//schematic")
libraries = {library.get("name"): library for library in schematic.find("libraries")}
parts = {part.get("name"): part for part in schematic.find("parts")}


def named(elements, name):
    return next(element for element in elements if element.get("name") == name)


def pad(reference, gate, pin):
    """The pad of a pin, or None for a symbol without a package."""
    part = parts[reference]
    sets = libraries[part.get("library")].iter("deviceset")
    device = named(named(sets, part.get("deviceset")).find("devices"), part.get("device") or "")
    connects = device.iter("connect")
    return next((c.get("pad") for c in connects if (c.get("gate"), c.get("pin")) == (gate, pin)), None)


nets = defaultdict(set)
for net in schematic.iter("net"):
    for ref in net.iter("pinref"):
        reference, pin = ref.get("part"), ref.get("pin")
        # A test point is no component.
        if (number := pad(reference, ref.get("gate"), pin)) and not reference.startswith(("TP_", "GND_TP")):
            nets[net.get("name")].add(f"{reference}.{number}={pin.replace(' ', '_')}")
for name, pads in sorted(nets.items()):
    print(name, *sorted(pads))
