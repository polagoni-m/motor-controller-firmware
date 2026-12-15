"""Tests for tools/lifecycle/trace.py, the traceability generator.

The generator must fail on any dangling reference: a requirement naming an
architecture item, test, or evidence file that does not exist, a test that
is not in the recorded run or did not pass, a risk control naming an
unknown requirement, a hazard naming an unknown control, or a hazard that
takes credit for an untested control.

    python -m pytest tests/lifecycle -v
"""

from __future__ import annotations

import copy
import importlib.util
import shutil
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
# loaded under its own name: "trace" would shadow the standard-library module
_spec = importlib.util.spec_from_file_location("lifecycle_trace",
                                               ROOT / "tools/lifecycle/trace.py")
trace = importlib.util.module_from_spec(_spec)
sys.modules["lifecycle_trace"] = trace
_spec.loader.exec_module(trace)


@pytest.fixture(scope="module")
def base():
    model = trace.load_model(ROOT / trace.TRACE_DIR)
    tests = trace.discover_tests(ROOT)
    run = trace.load_run(ROOT, None, None)
    return model, tests, run


def check(model, tests, run):
    return trace.validate(model, ROOT, tests, run).errors


def req(model, rid):
    return next(r for r in model.requirements if r["id"] == rid)


# ------------------------------------------------------------ the real model
def test_repository_trace_has_no_dangling_references(base):
    model, tests, run = base
    assert check(model, tests, run) == []


def test_generated_documents_are_up_to_date():
    assert trace.main(["--check"]) == 0


def test_discovery_matches_twister_identifiers(base):
    _, tests, run = base
    executed = {t for t, s in run.cases.items() if s == "passed"}
    ztests = {t for t, ref in tests.items() if ref.kind in ("ztest", "console")}
    # every case twister ran is found in the sources, and vice versa
    assert executed == ztests


def test_gaps_are_reported_not_hidden(base):
    model, tests, run = base
    res = trace.validate(model, ROOT, tests, run)
    without = res.gaps["requirements_without_tests"]
    assert without, "the model is expected to list requirements without tests"
    for rid in without:
        assert res.req_status[rid]["coverage"] == "none"
    assert res.summary["requirements_by_coverage"].get("none", 0) == len(without)


# ------------------------------------------------------- dangling references
def test_unknown_architecture_item_fails(base):
    model, tests, run = copy.deepcopy(base)
    req(model, "SRS-PRT-001")["arch"].append("SU-DOES-NOT-EXIST")
    assert any("SU-DOES-NOT-EXIST" in e for e in check(model, tests, run))


def test_test_missing_from_sources_fails(base):
    model, tests, run = copy.deepcopy(base)
    req(model, "SRS-PRT-001")["tests"].append("motorctl.unit.fault.no_such_case")
    errs = check(model, tests, run)
    assert any("no_such_case" in e and "test sources" in e for e in errs)


def test_test_missing_from_run_record_fails(base):
    model, tests, run = copy.deepcopy(base)
    del run.cases["motorctl.unit.fault.stall"]
    errs = check(model, tests, run)
    assert any("motorctl.unit.fault.stall" in e and "twister record" in e for e in errs)


def test_failed_test_fails(base):
    model, tests, run = copy.deepcopy(base)
    run.cases["motorctl.sil.sil.stall_detection"] = "failed"
    assert any("stall_detection" in e and "failed" in e for e in check(model, tests, run))


def test_pytest_missing_from_log_fails(base):
    model, tests, run = copy.deepcopy(base)
    run.pytest.pop("tests/dbc/test_dbc.py::test_no_overlapping_signals")
    assert any("test_no_overlapping_signals" in e for e in check(model, tests, run))


def test_missing_evidence_file_fails(base):
    model, tests, run = copy.deepcopy(base)
    req(model, "SRS-PRT-002")["evidence"].append("results/sil/no_such_file.csv")
    assert any("no_such_file.csv" in e for e in check(model, tests, run))


def test_missing_item_path_fails(base):
    model, tests, run = copy.deepcopy(base)
    model.items[1]["paths"].append("lib/motorctl/src/gone.c")
    assert any("gone.c" in e for e in check(model, tests, run))


def test_control_with_unknown_requirement_fails(base):
    model, tests, run = copy.deepcopy(base)
    model.controls[0]["requirements"].append("SRS-PRT-999")
    assert any("SRS-PRT-999" in e for e in check(model, tests, run))


def test_hazard_with_unknown_control_fails(base):
    model, tests, run = copy.deepcopy(base)
    model.hazards[0]["controls"].append("RC-99")
    assert any("RC-99" in e for e in check(model, tests, run))


def test_duplicate_id_fails(base):
    model, tests, run = copy.deepcopy(base)
    model.requirements.append(copy.deepcopy(model.requirements[0]))
    assert any("duplicate requirement" in e for e in check(model, tests, run))


def test_credit_for_unverified_control_fails(base):
    model, tests, run = copy.deepcopy(base)
    haz = next(h for h in model.hazards if h["controls"] == ["RC-16"])
    haz["p_after"] = haz["p_before"] - 1
    assert any(haz["id"] in e and "unverified" in e for e in check(model, tests, run))


def test_coverage_none_with_tests_fails(base):
    model, tests, run = copy.deepcopy(base)
    r = req(model, "SRS-PRT-001")
    r["coverage"] = "none"
    r["note"] = "x"
    assert any("SRS-PRT-001" in e and "coverage is 'none'" in e for e in check(model, tests, run))


def test_cli_exits_nonzero_on_dangling_reference(tmp_path):
    tdir = tmp_path / "trace"
    shutil.copytree(ROOT / trace.TRACE_DIR, tdir)
    p = tdir / "requirements.yaml"
    data = yaml.safe_load(p.read_text(encoding="utf-8"))
    data["requirements"][0]["tests"].append("motorctl.app.no_such_scenario")
    p.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    assert trace.main(["--trace-dir", str(tdir)]) == 2
