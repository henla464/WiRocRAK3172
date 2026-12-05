#!/usr/bin/env python3
"""Check custom_at.cpp's punch de-interleave maps against WiRoc-Python-2.

wiroc_ack_requested() de-interleaves a punch into the logical byte order the
host hashes over, so its maps must stay the inverse of the host's
`InterleavingInAirOrder`.  They silently drifted once already: the host dropped
the SN3 byte (WiRoc-Python-2 commit 9dacf04, "Shorten punch payloads"), the
firmware tables were not updated, and the module-level ACK stopped matching any
punch at all -- with no error anywhere, just a permanent silent fallback to the
host's own ACK.  This compares both sources of truth so that drift fails loudly.

Usage:  tools/check_punch_interleave.py [path-to-WiRoc-Python-2]
Exits non-zero on any mismatch.
"""

import ast
import os
import re
import sys

TYPES = [
    # (firmware array name, Python class name)
    ("k_air_punch",                   "LoraRadioMessagePunchReDCoSRS"),
    ("k_air_punch_subsecond",         "LoraRadioMessagePunchSubSecondRS"),
    ("k_air_punch_double",            "LoraRadioMessagePunchDoubleReDCoSRS"),
    ("k_air_punch_double_subsecond",  "LoraRadioMessagePunchDoubleSubSecondRS"),
]


def firmware_maps(path):
    """logical index -> air position, as the C arrays declare it."""
    src = open(path).read()
    out = {}
    for name, _ in TYPES:
        m = re.search(r"\b%s\s*\[\s*\d*\s*\]\s*=\s*\{(.*?)\}" % name, src, re.S)
        if not m:
            sys.exit("could not find %s in %s" % (name, path))
        body = re.sub(r"/\*.*?\*/", "", m.group(1), flags=re.S)
        out[name] = [int(x) for x in re.findall(r"\d+", body)]
    return out


def resolve_int_list(src, names, where):
    """Parse a list of ints / bare names / Class.attr into ints, without eval."""
    node = ast.parse(src, mode="eval").body
    if not isinstance(node, ast.List):
        sys.exit("%s: InterleavingInAirOrder is not a list literal" % where)
    out = []
    for el in node.elts:
        if isinstance(el, ast.Constant) and isinstance(el.value, int):
            out.append(el.value)
        elif isinstance(el, ast.Name):
            out.append(names[el.id])
        elif isinstance(el, ast.Attribute):
            # The only form used is LoraRadioMessageReDCoSRS.H (the header, 0).
            out.append(getattr(names[el.value.id], el.attr))
        else:
            sys.exit("%s: unsupported entry %s" % (where, ast.dump(el)))
    return out


def python_maps(path):
    """Invert each class's InterleavingInAirOrder (air position -> logical)."""
    src = open(path).read()
    out = {}
    for _, cls in TYPES:
        if ("class %s(" % cls) not in src:
            sys.exit("could not find class %s in %s" % (cls, path))
        body = src.split("class %s(" % cls, 1)[1].split("\nclass ", 1)[0]
        # The air order is written in terms of the class's own field constants.
        ns = {"LoraRadioMessageReDCoSRS": type("H", (), {"H": 0})}
        for m in re.finditer(r"^    (\w+)\s*(?::\s*int\s*)?=\s*(\d+)\s*(?:#.*)?$",
                             body, re.M):
            ns[m.group(1)] = int(m.group(2))
        air_src = re.search(r"InterleavingInAirOrder\s*=\s*(\[.*?\])", body, re.S)
        if not air_src:
            sys.exit("no InterleavingInAirOrder in %s" % cls)
        air_order = resolve_int_list(air_src.group(1), ns, cls)
        inv = [None] * len(air_order)
        for air_pos, logical in enumerate(air_order):
            if not isinstance(logical, int) or not 0 <= logical < len(air_order):
                sys.exit("%s: logical index %r out of range" % (cls, logical))
            if inv[logical] is not None:
                sys.exit("%s: logical index %d listed twice" % (cls, logical))
            inv[logical] = air_pos
        out[cls] = inv
    return out


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    cpp = os.path.join(here, os.pardir, "custom_at.cpp")
    py_root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        here, os.pardir, os.pardir, os.pardir, "WiRoc-Python-2")
    py = os.path.join(py_root, "loraradio", "LoraRadioMessageRS.py")
    if not os.path.exists(py):
        sys.exit("WiRoc-Python-2 not found at %s (pass its path as argv[1])" % py_root)

    fw = firmware_maps(cpp)
    host = python_maps(py)
    failures = 0
    for name, cls in TYPES:
        got, want = fw[name], host[cls]
        # A map must be a permutation, or de-interleaving would drop/duplicate bytes.
        if sorted(got) != list(range(len(got))):
            print("FAIL %s is not a permutation of 0..%d" % (name, len(got) - 1))
            failures += 1
        elif got != want:
            print("FAIL %s != inverse(%s.InterleavingInAirOrder)" % (name, cls))
            print("  firmware: %s" % got)
            print("  expected: %s" % want)
            failures += 1
        else:
            print("ok   %-30s %2d bytes" % (name, len(got)))
    if failures:
        sys.exit("%d map(s) out of sync with the host" % failures)
    print("all punch de-interleave maps match WiRoc-Python-2")


if __name__ == "__main__":
    main()
