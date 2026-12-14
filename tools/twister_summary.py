#!/usr/bin/env python3
"""Summarize a twister run (twister.json) as results/tests/twister_summary.md.

    west twister -T app -T tests -p native_sim -p nucleo_g474re -O build/twister-out
    tools/twister_summary.py build/twister-out/twister.json results/tests/twister_summary.md
"""

from __future__ import annotations

import json
import re
import sys
from collections import Counter
from pathlib import Path


def main(src: Path, dst: Path) -> int:
    data = json.loads(src.read_text(encoding="utf-8"))
    env = data.get("environment", {})
    rows, totals = [], Counter()
    for ts in sorted(data["testsuites"], key=lambda t: (t["platform"], t["name"])):
        cases = Counter(tc.get("status", "?") for tc in ts.get("testcases", []))
        totals.update(cases)
        mem = ""
        for blog in src.parent.glob(f"{ts['platform'].replace('/', '_')}/**/"
                                    f"{ts['name']}/build.log"):
            m = re.search(r"FLASH:\s+(\d+) B.*?RAM:\s+(\d+) B", blog.read_text(errors="replace"),
                          re.S)
            if m:
                mem = f"{int(m.group(1)):,} B flash, {int(m.group(2)):,} B RAM"
        rows.append(f"| `{ts['name']}` | {ts['platform']} | {ts['status']} | "
                    f"{cases.get('passed', 0)} / {sum(cases.values())} | {mem} |")
    lines = [
        "# Twister run",
        "",
        f"Zephyr {env.get('zephyr_version', '?')}, toolchain {env.get('toolchain', '?')}, "
        f"run {env.get('run_date', '?')} on {env.get('os', '?')}.",
        "",
        "| Test suite | Platform | Status | Test cases passed | Footprint |",
        "|---|---|---|---|---|",
        *rows,
        "",
        "Test cases by status: "
        + ", ".join(f"{n} {k}" for k, n in sorted(totals.items()))
        + " (\"not run\" = built only, no hardware attached).",
        "",
    ]
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1]), Path(sys.argv[2])))
