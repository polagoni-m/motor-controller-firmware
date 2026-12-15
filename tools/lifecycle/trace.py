#!/usr/bin/env python3
"""Traceability for the lifecycle documentation package (docs/lifecycle/).

Reads the YAML model in docs/lifecycle/trace/ (requirements, architecture,
risk), checks every reference in it, and generates the traceability report
and the generated tables of the lifecycle documents, so they cannot drift
from the model.

Checks (any failure is an error, exit status 2):
  * IDs are well formed and unique;
  * every architecture item a requirement names exists, every item's parent
    exists and every path it lists exists in the repository;
  * every test a requirement or risk control names exists in the test
    sources (ZTEST()/ZTEST_F() in a twister test directory, a twister
    scenario in testcase.yaml / sample.yaml, or a pytest function) AND in
    the recorded run (twister.json or its committed extract, the pytest log)
    with status "passed" ("not run" is accepted only for build-only
    scenarios);
  * every evidence / review file exists;
  * every requirement a risk control names and every control a hazard names
    exists;
  * a hazard may only claim a lower probability after its controls if none
    of the controls it credits is unverified.

Gaps (requirements without tests, partial coverage, unverified controls,
risk that stays above "acceptable") are reported, not treated as errors:
reporting them honestly is the point of the exercise.

    tools/lifecycle/trace.py                 # check, print the summary
    tools/lifecycle/trace.py --write         # check, regenerate the outputs
    tools/lifecycle/trace.py --check         # check, fail if outputs are stale
    tools/lifecycle/trace.py --twister build/twister-out/twister.json
                                             # check against a fresh run
    tools/lifecycle/trace.py --extract-twister build/twister-out/twister.json
                                             # write results/lifecycle/twister_cases.json

Documentation exercise on a hobby/portfolio firmware, structured after
IEC 62304 / ISO 14971; not a medical device.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
TRACE_DIR = Path("docs/lifecycle/trace")
TWISTER_RECORD = Path("results/lifecycle/twister_cases.json")
PYTEST_LOG = Path("results/lifecycle/dbc_pytest_output.txt")
SUMMARY_JSON = Path("results/lifecycle/trace_summary.json")
REPORT_MD = Path("docs/lifecycle/07_traceability.md")
DOC_REQ = Path("docs/lifecycle/03_requirements.md")
DOC_ARCH = Path("docs/lifecycle/04_architecture.md")
DOC_RISK = Path("docs/lifecycle/05_risk_management.md")

RE_REQ = re.compile(r"^SRS-[A-Z0-9]{3}-\d{3}$")
RE_RC = re.compile(r"^RC-\d{2}$")
RE_HAZ = re.compile(r"^HAZ-\d{2}$")
RE_ARCH = re.compile(r"^(?:(?:SS|SI|SU|TS)-[A-Z0-9][A-Z0-9-]*|SOUP-\d{2})$")
RE_ZTEST = re.compile(r"^\s*ZTEST(?:_F|_USER|_USER_F)?\(\s*(\w+)\s*,\s*(\w+)\s*\)", re.M)
RE_PYTEST_DEF = re.compile(r"^def (test_\w+)\(", re.M)
RE_PYTEST_RES = re.compile(r"^(\S+::test_\w+) (PASSED|FAILED|ERROR|SKIPPED|XFAIL|XPASS)", re.M)

AREAS = {
    "SYS": "System",
    "CTL": "Control",
    "PRT": "Protection",
    "CAN": "CAN protocol",
    "UDS": "UDS diagnostics and download",
    "STO": "Storage",
    "J19": "J1939",
}

DISCLAIMER = (
    "> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware: lifecycle\n"
    "> documentation structured after IEC 62304 / ISO 14971. The firmware is not a medical\n"
    "> device and has only run in simulation (Zephyr native_sim). The surgical-robot joint\n"
    "> actuator is an imagined context. See [README.md](README.md)."
)


# --------------------------------------------------------------------------- model
@dataclass
class Model:
    requirements: list[dict]
    system: dict
    items: list[dict]
    scales: dict
    controls: list[dict]
    hazards: list[dict]


@dataclass
class TestRef:
    kind: str  # ztest | console | build-only | pytest
    source: str


@dataclass
class RunRecord:
    meta: dict
    cases: dict[str, str]  # twister identifier -> status
    pytest: dict[str, str]  # node id -> status
    pytest_source: str


@dataclass
class Result:
    errors: list[str] = field(default_factory=list)
    summary: dict = field(default_factory=dict)
    gaps: dict = field(default_factory=dict)
    test_status: dict[str, str] = field(default_factory=dict)
    req_status: dict[str, dict] = field(default_factory=dict)
    rc_status: dict[str, dict] = field(default_factory=dict)
    haz_status: dict[str, dict] = field(default_factory=dict)


def _load_yaml(path: Path) -> dict:
    with path.open(encoding="utf-8") as fh:
        return yaml.safe_load(fh) or {}


def load_model(trace_dir: Path) -> Model:
    req = _load_yaml(trace_dir / "requirements.yaml")
    arch = _load_yaml(trace_dir / "architecture.yaml")
    risk = _load_yaml(trace_dir / "risk.yaml")
    return Model(
        requirements=req.get("requirements") or [],
        system=arch.get("system") or {},
        items=arch.get("items") or [],
        scales=risk.get("scales") or {},
        controls=risk.get("controls") or [],
        hazards=risk.get("hazards") or [],
    )


# ---------------------------------------------------------------- test discovery
def discover_tests(root: Path) -> dict[str, TestRef]:
    """All test identifiers that exist in the sources, in twister / pytest form."""
    found: dict[str, TestRef] = {}
    ymls = sorted(root.glob("tests/**/testcase.yaml")) + sorted(root.glob("app/**/sample.yaml"))
    for yml in ymls:
        data = _load_yaml(yml)
        common = data.get("common") or {}
        ztests: list[tuple[str, str, str]] = []
        src = yml.parent / "src"
        if src.is_dir():
            for c in sorted(src.rglob("*.c")):
                text = c.read_text(encoding="utf-8", errors="replace")
                for m in RE_ZTEST.finditer(text):
                    ztests.append((m.group(1), m.group(2), c.relative_to(root).as_posix()))
        for scen, cfg in (data.get("tests") or {}).items():
            cfg = cfg or {}
            harness = cfg.get("harness", common.get("harness"))
            build_only = bool(cfg.get("build_only", common.get("build_only", False)))
            rel = yml.relative_to(root).as_posix()
            if build_only:
                found[scen] = TestRef("build-only", rel)
            elif harness and harness != "ztest":
                found[scen] = TestRef("console" if harness == "console" else harness, rel)
            else:
                for suite, name, path in ztests:
                    case = name[5:] if name.startswith("test_") else name
                    found[f"{scen}.{suite}.{case}"] = TestRef("ztest", path)
    for py in sorted(root.glob("tests/**/test_*.py")):
        rel = py.relative_to(root).as_posix()
        for m in RE_PYTEST_DEF.finditer(py.read_text(encoding="utf-8", errors="replace")):
            found[f"{rel}::{m.group(1)}"] = TestRef("pytest", rel)
    return found


# ----------------------------------------------------------------- run records
_STATUS_RANK = {"passed": 0, "not run": 1, "skipped": 2, "filtered": 2, "failed": 3, "error": 3,
                "blocked": 3}


def load_twister(path: Path) -> tuple[dict, dict[str, str]]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if "testsuites" in data:  # raw twister.json
        env = data.get("environment", {})
        meta = {
            "zephyr_version": env.get("zephyr_version", "?"),
            "run_date": env.get("run_date", "?"),
            "os": env.get("os", "?"),
            "platforms": sorted({ts.get("platform", "?") for ts in data["testsuites"]}),
            "source": "twister.json",
        }
        cases: dict[str, str] = {}
        for ts in data["testsuites"]:
            for tc in ts.get("testcases", []):
                st = tc.get("status", "?")
                old = cases.get(tc["identifier"])
                if old is None or _STATUS_RANK.get(st, 9) > _STATUS_RANK.get(old, 9):
                    cases[tc["identifier"]] = st
        return meta, cases
    meta = dict(data.get("run", {}))
    meta["source"] = "extract"
    return meta, {c["id"]: c["status"] for c in data.get("cases", [])}


def extract_twister(src: Path, dst: Path, commit: str) -> dict:
    meta, cases = load_twister(src)
    meta.pop("source", None)
    meta["firmware_commit"] = commit
    out = {
        "note": "Extract of build/twister-out/twister.json: one entry per test case "
                "(scenario.suite.case as twister reports it). Generated by "
                "tools/lifecycle/trace.py --extract-twister.",
        "run": meta,
        "totals": _count(cases.values()),
        "cases": [{"id": k, "status": cases[k]} for k in sorted(cases)],
    }
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    return out


def _count(statuses) -> dict[str, int]:
    out: dict[str, int] = {}
    for s in statuses:
        out[s] = out.get(s, 0) + 1
    return dict(sorted(out.items()))


def load_pytest_log(path: Path) -> dict[str, str]:
    if not path.is_file():
        return {}
    text = path.read_text(encoding="utf-8", errors="replace")
    return {m.group(1): m.group(2).lower() for m in RE_PYTEST_RES.finditer(text)}


def load_run(root: Path, twister: Path | None, pytest_log: Path | None) -> RunRecord:
    tw = twister if twister else root / TWISTER_RECORD
    meta, cases = load_twister(tw)
    pl = pytest_log if pytest_log else root / PYTEST_LOG
    return RunRecord(meta=meta, cases=cases, pytest=load_pytest_log(pl), pytest_source=str(pl))


# ------------------------------------------------------------------ validation
def _region(scales: dict, severity: int, prob: int) -> str:
    row = scales["matrix"][severity]
    return row[prob - 1]


def validate(model: Model, root: Path, tests: dict[str, TestRef], run: RunRecord) -> Result:
    res = Result()
    err = res.errors

    # ---- ids
    def check_ids(objs, regex, what):
        seen = set()
        for o in objs:
            oid = o.get("id", "")
            if not regex.match(str(oid)):
                err.append(f"{what} id {oid!r} is malformed")
            if oid in seen:
                err.append(f"duplicate {what} id {oid}")
            seen.add(oid)
        return seen

    req_ids = check_ids(model.requirements, RE_REQ, "requirement")
    item_ids = check_ids(model.items, RE_ARCH, "architecture item")
    sys_id = model.system.get("id")
    if sys_id:
        item_ids.add(sys_id)
    rc_ids = check_ids(model.controls, RE_RC, "risk control")
    check_ids(model.hazards, RE_HAZ, "hazard")

    # ---- architecture
    for it in model.items:
        if it.get("parent") not in item_ids:
            err.append(f"{it['id']}: parent {it.get('parent')!r} does not exist")
        for p in it.get("paths") or []:
            if not (root / p).exists():
                err.append(f"{it['id']}: path {p} does not exist")
        if it.get("kind") == "soup" and it.get("paths"):
            err.append(f"{it['id']}: SOUP items live outside the repository (no paths)")

    # ---- tests
    def test_status(tid: str, owner: str) -> str:
        if tid in res.test_status:
            return res.test_status[tid]
        ref = tests.get(tid)
        if ref is None:
            err.append(f"{owner}: test {tid} does not exist in the test sources")
            st = "missing"
        elif ref.kind == "pytest":
            st = run.pytest.get(tid, "missing")
            if st == "missing":
                err.append(f"{owner}: test {tid} is not in the pytest log {run.pytest_source}")
            elif st != "passed":
                err.append(f"{owner}: test {tid} has status {st} in the pytest log")
        else:
            st = run.cases.get(tid, "missing")
            if st == "missing":
                err.append(f"{owner}: test {tid} is not in the twister record")
            elif st == "not run" and ref.kind == "build-only":
                pass
            elif st != "passed":
                err.append(f"{owner}: test {tid} has status {st} in the twister record")
        res.test_status[tid] = st
        return st

    def check_files(paths, owner, what):
        for p in paths or []:
            if not (root / p).is_file():
                err.append(f"{owner}: {what} file {p} does not exist")

    # ---- requirements
    for r in model.requirements:
        rid = r["id"]
        for key in ("title", "text"):
            if not r.get(key):
                err.append(f"{rid}: missing {key}")
        if not r.get("arch"):
            err.append(f"{rid}: names no architecture item")
        for a in r.get("arch") or []:
            if a not in item_ids:
                err.append(f"{rid}: architecture item {a} does not exist")
        check_files(r.get("evidence"), rid, "evidence")
        statuses = [test_status(t, rid) for t in r.get("tests") or []]
        passed = sum(1 for s in statuses if s == "passed")
        cov = r.get("coverage", "full" if statuses else "none")
        if not statuses and cov != "none":
            err.append(f"{rid}: no tests but coverage is {cov!r}")
        if statuses and cov == "none":
            err.append(f"{rid}: has tests but coverage is 'none'")
        if cov not in ("full", "partial", "none"):
            err.append(f"{rid}: coverage {cov!r} is not full/partial/none")
        if cov in ("partial", "none") and not r.get("note"):
            err.append(f"{rid}: coverage {cov} needs a note")
        if cov == "full" and passed < len(statuses):
            cov = "partial"  # a build-only scenario cannot give full coverage
        res.req_status[rid] = {"tests": len(statuses), "passed": passed, "coverage": cov}

    # ---- controls
    req_by_id = {r["id"]: r for r in model.requirements}
    for c in model.controls:
        cid = c["id"]
        if c.get("type") not in ("design", "protective", "external", "information"):
            err.append(f"{cid}: type {c.get('type')!r} is not design/protective/external/information")
        tids: list[str] = []
        covs: list[str] = []
        for rq in c.get("requirements") or []:
            if rq not in req_ids:
                err.append(f"{cid}: requirement {rq} does not exist")
                continue
            tids += req_by_id[rq].get("tests") or []
            covs.append(res.req_status[rq]["coverage"])
        own = c.get("tests") or []
        tids += own
        for t in own:
            test_status(t, cid)
        check_files(c.get("review"), cid, "review")
        tids = list(dict.fromkeys(tids))
        passed = sum(1 for t in tids if res.test_status.get(t) == "passed")
        if c.get("type") == "information":
            status = "by review" if c.get("review") else "unverified"
        elif passed == 0:
            status = "unverified"
        elif all(v == "full" for v in covs):
            status = "verified"
        else:
            status = "partial"
        if c.get("type") == "external" and status != "unverified":
            status = "model only"
        res.rc_status[cid] = {"tests": len(tids), "passed": passed, "status": status,
                              "requirements": list(c.get("requirements") or [])}

    # ---- hazards
    sev_keys = set((model.scales.get("severity") or {}).keys())
    prob_keys = set((model.scales.get("probability") or {}).keys())
    for h in model.hazards:
        hid = h["id"]
        for k in ("severity", "p_before", "p_after"):
            if k not in h:
                err.append(f"{hid}: missing {k}")
        if h.get("severity") not in sev_keys:
            err.append(f"{hid}: severity {h.get('severity')} not on the scale")
            continue
        if h.get("p_before") not in prob_keys or h.get("p_after") not in prob_keys:
            err.append(f"{hid}: probability not on the scale")
            continue
        if h["p_after"] > h["p_before"]:
            err.append(f"{hid}: probability after controls is higher than before")
        credited = h.get("controls") or []
        for c in credited:
            if c not in rc_ids:
                err.append(f"{hid}: risk control {c} does not exist")
        if h["p_after"] < h["p_before"]:
            weak = [c for c in credited if c in res.rc_status
                    and res.rc_status[c]["status"] == "unverified"]
            if weak:
                err.append(f"{hid}: claims a lower probability but credits unverified "
                           f"control(s) {', '.join(weak)}")
            useful = [c for c in credited if c in res.rc_status
                      and res.rc_status[c]["status"] in ("verified", "partial")]
            if not useful:
                err.append(f"{hid}: claims a lower probability without a tested software control")
        res.haz_status[hid] = {
            "before": _region(model.scales, h["severity"], h["p_before"]),
            "after": _region(model.scales, h["severity"], h["p_after"]),
        }

    _summarise(model, tests, run, res)
    return res


def _summarise(model: Model, tests: dict[str, TestRef], run: RunRecord, res: Result) -> None:
    reqs = model.requirements
    linked = sorted({t for r in reqs for t in (r.get("tests") or [])}
                    | {t for c in model.controls for t in (c.get("tests") or [])})
    linked_tw = [t for t in linked if tests.get(t) and tests[t].kind != "pytest"]
    linked_py = [t for t in linked if tests.get(t) and tests[t].kind == "pytest"]
    unlinked = sorted(t for t in run.cases if t not in linked)
    req_cov = _count(s["coverage"] for s in res.req_status.values())
    units = [i for i in model.items if i.get("kind") == "unit"]
    used_items = {a for r in reqs for a in (r.get("arch") or [])}
    units_without = sorted(u["id"] for u in units if u["id"] not in used_items)
    res.summary = {
        "requirements": len(reqs),
        "requirements_safety_related": sum(1 for r in reqs if r.get("safety")),
        "requirements_by_coverage": req_cov,
        "requirements_with_passing_test": sum(1 for s in res.req_status.values() if s["passed"]),
        "architecture_items": sum(1 for i in model.items if i.get("kind") == "item"),
        "architecture_units": len(units),
        "soup_items": sum(1 for i in model.items if i.get("kind") == "soup"),
        "risk_controls": len(model.controls),
        "risk_controls_by_status": _count(s["status"] for s in res.rc_status.values()),
        "hazards": len(model.hazards),
        "hazards_by_region_before": _count(s["before"] for s in res.haz_status.values()),
        "hazards_by_region_after": _count(s["after"] for s in res.haz_status.values()),
        "tests_linked": len(linked),
        "tests_linked_twister": len(linked_tw),
        "tests_linked_pytest": len(linked_py),
        "tests_linked_passed": sum(1 for t in linked if res.test_status.get(t) == "passed"),
        "twister_cases_in_record": len(run.cases),
        "twister_cases_by_status": _count(run.cases.values()),
        "twister_cases_not_linked": len(unlinked),
        "pytest_cases_in_log": len(run.pytest),
        "run": {k: v for k, v in run.meta.items() if k != "source"},
    }
    res.gaps = {
        "requirements_without_tests": [r["id"] for r in reqs
                                       if res.req_status.get(r["id"], {}).get("tests", 0) == 0],
        "requirements_partial": [r["id"] for r in reqs
                                 if res.req_status.get(r["id"], {}).get("coverage") == "partial"],
        "controls_not_fully_verified": [c for c, s in res.rc_status.items()
                                        if s["status"] not in ("verified", "by review")],
        "hazards_not_acceptable_after_controls": [h for h, s in res.haz_status.items()
                                                  if s["after"] != "A"],
        "units_without_requirements": units_without,
        "twister_cases_not_linked": unlinked,
    }


# ------------------------------------------------------------------ rendering
def _md_escape(s: str) -> str:
    return " ".join(str(s).split()).replace("|", "\\|")


def _tests_cell(ids: list[str], status: dict[str, str]) -> str:
    if not ids:
        return "**none**"
    parts = []
    for t in ids:
        st = status.get(t, "?")
        parts.append(f"`{t}`" + ("" if st == "passed" else f" ({st})"))
    return "<br>".join(parts)


def render_requirements(model: Model, res: Result) -> str:
    out = []
    by_area: dict[str, list[dict]] = {}
    for r in model.requirements:
        by_area.setdefault(r["id"].split("-")[1], []).append(r)
    for area, rows in by_area.items():
        out += [f"### {AREAS.get(area, area)} (SRS-{area})", "",
                "| ID | Title | Requirement | Safety | Items | Coverage |",
                "|---|---|---|---|---|---|"]
        for r in rows:
            st = res.req_status[r["id"]]
            cov = st["coverage"] + (f" ({st['passed']}/{st['tests']} passed)" if st["tests"] else "")
            out.append(f"| {r['id']} | {_md_escape(r['title'])} | {_md_escape(r['text'])} | "
                       f"{'yes' if r.get('safety') else 'no'} | {', '.join(r.get('arch') or [])} | "
                       f"{cov} |")
        out.append("")
    return "\n".join(out).rstrip() + "\n"


def render_items(model: Model) -> str:
    reqs_of: dict[str, list[str]] = {}
    for r in model.requirements:
        for a in r.get("arch") or []:
            reqs_of.setdefault(a, []).append(r["id"])
    out = ["| ID | Kind | Parent | Name | Paths | Requirements |", "|---|---|---|---|---|---|"]
    for it in model.items:
        paths = "<br>".join(f"`{p}`" for p in it.get("paths") or []) or "outside the repository"
        rq = ", ".join(reqs_of.get(it["id"], [])) or "-"
        out.append(f"| {it['id']} | {it.get('kind')} | {it.get('parent')} | "
                   f"{_md_escape(it.get('name', ''))} | {paths} | {rq} |")
    return "\n".join(out) + "\n"


def render_scales(model: Model) -> str:
    s = model.scales
    out = ["| Severity | Name | Meaning |", "|---|---|---|"]
    out += [f"| S{k} | {v['name']} | {v['meaning']} |" for k, v in s["severity"].items()]
    out += ["", "| Probability | Name | Meaning |", "|---|---|---|"]
    out += [f"| P{k} | {v['name']} | {v['meaning']} |" for k, v in s["probability"].items()]
    probs = list(s["probability"].keys())
    out += ["", "| Severity \\ Probability | " + " | ".join(f"P{p}" for p in probs) + " |",
            "|---|" + "---|" * len(probs)]
    for sev, row in s["matrix"].items():
        out.append(f"| S{sev} | " + " | ".join(row) + " |")
    out += ["", "A = acceptable, R = reduce further and accept only after a benefit-risk "
                "review, U = unacceptable."]
    return "\n".join(out) + "\n"


def render_hazards(model: Model, res: Result) -> str:
    out = ["| ID | Hazard | Sequence of events | Hazardous situation | Harm | S | P before | "
           "Region | Controls | P after | Residual |",
           "|---|---|---|---|---|---|---|---|---|---|---|"]
    for h in model.hazards:
        st = res.haz_status.get(h["id"], {"before": "?", "after": "?"})
        out.append(
            f"| {h['id']} | {_md_escape(h['hazard'])} | {_md_escape(h['sequence'])} | "
            f"{_md_escape(h['situation'])} | {_md_escape(h['harm'])} | S{h['severity']} | "
            f"P{h['p_before']} | {st['before']} | {', '.join(h.get('controls') or [])} | "
            f"P{h['p_after']} | {st['after']} |")
    return "\n".join(out) + "\n"


def render_controls(model: Model, res: Result) -> str:
    haz_of: dict[str, list[str]] = {}
    for h in model.hazards:
        for c in h.get("controls") or []:
            haz_of.setdefault(c, []).append(h["id"])
    out = ["| ID | Control | Type | Hazards | Requirements | Tests passed | Verification |",
           "|---|---|---|---|---|---|---|"]
    for c in model.controls:
        st = res.rc_status[c["id"]]
        reqs = ", ".join(c.get("requirements") or []) or "-"
        out.append(f"| {c['id']} | {_md_escape(c['title'])}: {_md_escape(c['text'])} | "
                   f"{c['type']} | {', '.join(haz_of.get(c['id'], [])) or '-'} | {reqs} | "
                   f"{st['passed']} / {st['tests']} | {st['status']} |")
    return "\n".join(out) + "\n"


def render_report(model: Model, res: Result, run: RunRecord) -> str:
    s = res.summary
    g = res.gaps
    meta = run.meta
    rc_of: dict[str, list[str]] = {}
    for c in model.controls:
        for rq in c.get("requirements") or []:
            rc_of.setdefault(rq, []).append(c["id"])
    haz_of: dict[str, list[str]] = {}
    for h in model.hazards:
        for c in h.get("controls") or []:
            haz_of.setdefault(c, []).append(h["id"])
    item_paths = {i["id"]: i.get("paths") or [] for i in model.items}

    def kv(d: dict) -> str:
        return ", ".join(f"{v} {k}" for k, v in d.items()) or "none"

    lines = [
        "# 7. Traceability",
        "",
        DISCLAIMER,
        "",
        "<!-- Generated by tools/lifecycle/trace.py from docs/lifecycle/trace/*.yaml and the "
        "recorded test run. Do not edit by hand. -->",
        "",
        "Chain: requirement -> architecture item -> risk control -> test -> result. Every "
        "reference below was checked by `tools/lifecycle/trace.py`: the test exists in the "
        "sources and passed in the recorded run (a build-only scenario counts as built, "
        "not run).",
        "",
        "Recorded run: twister on "
        f"{', '.join(meta.get('platforms', []))}, Zephyr {meta.get('zephyr_version', '?')}, "
        f"{meta.get('run_date', '?')}"
        + (f", firmware `{meta['firmware_commit']}`" if meta.get("firmware_commit") else "")
        + f" ([twister_cases.json](../../{TWISTER_RECORD.as_posix()})); pytest "
        f"([{PYTEST_LOG.name}](../../{PYTEST_LOG.as_posix()})).",
        "",
        "## Summary",
        "",
        "| Quantity | Value |",
        "|---|---|",
        f"| Requirements | {s['requirements']} ({s['requirements_safety_related']} safety-related) |",
        f"| Requirements by coverage | {kv(s['requirements_by_coverage'])} |",
        f"| Requirements with at least one passing test | {s['requirements_with_passing_test']} |",
        f"| Requirements without any test | {len(g['requirements_without_tests'])} |",
        f"| Architecture | {s['architecture_items']} items, {s['architecture_units']} units, "
        f"{s['soup_items']} SOUP items |",
        f"| Risk controls | {s['risk_controls']} ({kv(s['risk_controls_by_status'])}) |",
        f"| Hazards | {s['hazards']}; region before controls: "
        f"{kv(s['hazards_by_region_before'])}; after: {kv(s['hazards_by_region_after'])} |",
        f"| Tests linked | {s['tests_linked']} ({s['tests_linked_twister']} twister, "
        f"{s['tests_linked_pytest']} pytest), {s['tests_linked_passed']} passed in the "
        "recorded run |",
        f"| Twister test cases in the recorded run | {s['twister_cases_in_record']} "
        f"({kv(s['twister_cases_by_status'])}); {s['twister_cases_not_linked']} not linked to "
        "a requirement |",
        f"| Dangling references | {len(res.errors)} |",
        "",
        "## Requirement -> item -> control -> test -> result",
        "",
        "| Requirement | Items (files) | Risk controls | Tests | Result | Evidence |",
        "|---|---|---|---|---|---|",
    ]
    for r in model.requirements:
        st = res.req_status[r["id"]]
        items = "<br>".join(
            f"{a} ({', '.join(f'`{p}`' for p in item_paths.get(a, [])[:1]) or '-'})"
            for a in r.get("arch") or [])
        result = (f"{st['passed']}/{st['tests']} passed, {st['coverage']}" if st["tests"]
                  else "**no test**")
        ev = "<br>".join(f"[{Path(e).name}](../../{e})" for e in r.get("evidence") or []) or "-"
        lines.append(f"| **{r['id']}** {_md_escape(r['title'])} | {items} | "
                     f"{', '.join(rc_of.get(r['id'], [])) or '-'} | "
                     f"{_tests_cell(r.get('tests') or [], res.test_status)} | {result} | {ev} |")
    lines += [
        "",
        "## Risk control -> hazard -> verification",
        "",
        "| Risk control | Type | Hazards | Requirements | Tests passed | Verification |",
        "|---|---|---|---|---|---|",
    ]
    for c in model.controls:
        st = res.rc_status[c["id"]]
        lines.append(f"| **{c['id']}** {_md_escape(c['title'])} | {c['type']} | "
                     f"{', '.join(haz_of.get(c['id'], [])) or '-'} | "
                     f"{', '.join(c.get('requirements') or []) or '-'} | "
                     f"{st['passed']} / {st['tests']} | {st['status']} |")
    lines += [
        "",
        "Verification status: *verified* = every requirement of the control has full "
        "coverage and passing tests; *partial* = tests pass but at least one requirement is "
        "only partly covered or not at all; *unverified* = no passing test; *model only* = a "
        "hardware control tested only against the plant model; *by review* = information for "
        "safety, checked by reading the listed files.",
        "",
        "## Gaps",
        "",
        "Reported honestly; none of these is hidden by the numbers above.",
        "",
        "### Requirements without any test",
        "",
    ]
    req_by_id = {r["id"]: r for r in model.requirements}
    for rid in g["requirements_without_tests"] or []:
        lines.append(f"- **{rid}** {_md_escape(req_by_id[rid]['title'])}: "
                     f"{_md_escape(req_by_id[rid].get('note', ''))}")
    if not g["requirements_without_tests"]:
        lines.append("- none")
    lines += ["", "### Requirements with partial coverage", ""]
    for rid in g["requirements_partial"] or []:
        lines.append(f"- **{rid}** {_md_escape(req_by_id[rid]['title'])}: "
                     f"{_md_escape(req_by_id[rid].get('note', 'a linked scenario is build-only'))}")
    if not g["requirements_partial"]:
        lines.append("- none")
    lines += ["", "### Risk controls not fully verified", ""]
    for cid in g["controls_not_fully_verified"]:
        lines.append(f"- **{cid}**: {res.rc_status[cid]['status']}")
    lines += ["", "### Hazards whose residual risk is not in the acceptable region", ""]
    haz_by_id = {h["id"]: h for h in model.hazards}
    for hid in g["hazards_not_acceptable_after_controls"]:
        lines.append(f"- **{hid}** {_md_escape(haz_by_id[hid]['hazard'])}: "
                     f"{res.haz_status[hid]['after']}")
    lines += ["", "### Software units without a requirement", ""]
    lines += [f"- {u}" for u in g["units_without_requirements"]] or ["- none"]
    lines += ["", "### Twister test cases not linked to any requirement", "",
              "These are in the recorded run, but no requirement or risk control in this "
              "package names them.", ""]
    lines += [f"- `{t}`" for t in g["twister_cases_not_linked"]] or ["- none"]
    return "\n".join(lines) + "\n"


def splice(doc: str, name: str, body: str) -> str:
    begin = f"<!-- BEGIN GENERATED: {name} -->"
    end = f"<!-- END GENERATED: {name} -->"
    pat = re.compile(re.escape(begin) + r".*?" + re.escape(end), re.S)
    if not pat.search(doc):
        raise ValueError(f"marker {begin} not found")
    return pat.sub(lambda _m: f"{begin}\n{body}{end}", doc)


def outputs(model: Model, res: Result, run: RunRecord, root: Path) -> dict[Path, str]:
    out: dict[Path, str] = {}
    out[REPORT_MD] = render_report(model, res, run)
    summary = {"summary": res.summary, "gaps": res.gaps}
    out[SUMMARY_JSON] = json.dumps(summary, indent=1) + "\n"
    blocks = {
        DOC_REQ: {"requirements": render_requirements(model, res)},
        DOC_ARCH: {"items": render_items(model)},
        DOC_RISK: {"scales": render_scales(model), "hazards": render_hazards(model, res),
                   "controls": render_controls(model, res)},
    }
    for doc, parts in blocks.items():
        p = root / doc
        if not p.is_file():
            continue
        text = p.read_text(encoding="utf-8")
        for name, body in parts.items():
            text = splice(text, name, body)
        out[doc] = text
    return out


# ------------------------------------------------------------------------ CLI
def run_all(root: Path, trace_dir: Path, twister: Path | None, pytest_log: Path | None):
    model = load_model(trace_dir)
    tests = discover_tests(root)
    run = load_run(root, twister, pytest_log)
    return model, run, validate(model, root, tests, run)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--root", type=Path, default=ROOT)
    ap.add_argument("--trace-dir", type=Path, default=None)
    ap.add_argument("--twister", type=Path, default=None,
                    help="twister.json of a run, or the committed extract (default)")
    ap.add_argument("--pytest-log", type=Path, default=None)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--write", action="store_true", help="regenerate the outputs")
    g.add_argument("--check", action="store_true", help="fail if the outputs are stale")
    g.add_argument("--extract-twister", type=Path, metavar="TWISTER_JSON",
                   help="write results/lifecycle/twister_cases.json from a twister.json")
    ap.add_argument("--commit", default="", help="firmware commit for --extract-twister")
    a = ap.parse_args(argv)
    root = a.root.resolve()

    if a.extract_twister:
        out = extract_twister(a.extract_twister, root / TWISTER_RECORD, a.commit)
        print(f"wrote {TWISTER_RECORD}: {out['totals']}")
        return 0

    model, run, res = run_all(root, a.trace_dir or root / TRACE_DIR, a.twister, a.pytest_log)
    for e in res.errors:
        print(f"ERROR: {e}", file=sys.stderr)
    s = res.summary
    print(f"requirements {s['requirements']} {s['requirements_by_coverage']}, "
          f"risk controls {s['risk_controls']} {s['risk_controls_by_status']}, "
          f"hazards {s['hazards']}, tests linked {s['tests_linked']} "
          f"({s['tests_linked_passed']} passed), twister cases {s['twister_cases_in_record']}, "
          f"errors {len(res.errors)}")
    if res.errors:
        return 2

    if a.write or a.check:
        stale = []
        for rel, text in outputs(model, res, run, root).items():
            p = root / rel
            old = p.read_text(encoding="utf-8") if p.is_file() else None
            if old != text:
                stale.append(rel.as_posix())
                if a.write:
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_text(text, encoding="utf-8")
        if a.check and stale:
            print("stale generated files (run tools/lifecycle/trace.py --write): "
                  + ", ".join(stale), file=sys.stderr)
            return 1
        if a.write:
            print("updated: " + (", ".join(stale) or "nothing"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
