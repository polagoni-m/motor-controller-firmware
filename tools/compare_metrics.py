#!/usr/bin/env python3
"""Compare a freshly generated metrics.json with the committed one.

usage: compare_metrics.py <committed.json> <new.json> [--rel 0.05] [--abs 1e-3]

Per-unit absolute floors apply to keys ending in _s, _pct, _a, _rpm, ...

Every numeric leaf under "metrics" and "design" must agree within
max(abs_tol, rel_tol * |committed|). Exits 1 on any mismatch, so CI fails
if the README numbers can no longer be reproduced.
"""
import json
import math
import sys


def leaves(d, prefix=""):
    if isinstance(d, dict):
        for k, v in d.items():
            yield from leaves(v, f"{prefix}.{k}" if prefix else k)
    elif isinstance(d, (int, float)) and not isinstance(d, bool):
        yield prefix, float(d)


def unit_abs_tol(key, default):
    """Absolute floor per unit suffix (one log sample, display precision)."""
    for suffix, tol in (("_s", 1e-3), ("_pct", 0.1), ("_a", 5e-3), ("_rpm", 0.1),
                        ("_mnm", 0.01), ("_deg", 0.5), ("_hz", 0.5)):
        if key.endswith(suffix):
            return tol
    return default


def main():
    args = sys.argv[1:]
    if len(args) < 2:
        print(__doc__)
        return 2
    rel = float(args[args.index("--rel") + 1]) if "--rel" in args else 0.05
    abs_tol = float(args[args.index("--abs") + 1]) if "--abs" in args else 1e-3
    a = json.load(open(args[0]))
    b = json.load(open(args[1]))
    bad = 0
    n = 0
    for section in ("metrics", "design"):
        bl = dict(leaves(b.get(section, {})))
        for key, va in leaves(a.get(section, {})):
            n += 1
            vb = bl.get(key)
            if vb is None:
                print(f"MISSING {section}.{key}")
                bad += 1
                continue
            if math.isnan(va) and math.isnan(vb):
                continue
            tol = max(unit_abs_tol(key, abs_tol), rel * abs(va))
            if not abs(va - vb) <= tol:
                print(f"DIFF {section}.{key}: committed {va:.6g} new {vb:.6g}")
                bad += 1
    tests_a = a.get("tests", [])
    tests_b = b.get("tests", [])
    if [t[1] for t in tests_b].count("PASS") != len(tests_b) or len(tests_b) != len(tests_a):
        print(f"TESTS committed {len(tests_a)} new {len(tests_b)}: {tests_b}")
        bad += 1
    print(f"compared {n} values: {bad} mismatches")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
