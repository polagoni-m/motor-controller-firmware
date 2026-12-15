"""Offline checks of the FOC SIL results (results/foc/).

- the step-metric code agrees with a closed-form first-order response
- metrics recomputed from the logged CSV traces agree with the values the
  firmware-side test code printed (@metric)
- every requirement in foc_requirements.h is evaluated and passes
- the gains in the log equal the pole-zero cancellation design
- the discrete current-loop model predicts the SIL step

run: python3 -m pytest tests/foc_py -v -p no:cacheprovider
"""

import csv
import json
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tools"))

from analyze_foc import evaluate, read_requirements  # noqa: E402
from foc_design import design, discrete_current_step, gains, step_metrics  # noqa: E402

RES = os.path.join(ROOT, "results", "foc")


@pytest.fixture(scope="module")
def results():
    with open(os.path.join(RES, "metrics.json")) as f:
        return json.load(f)


def load_csv(name):
    with open(os.path.join(RES, "sil", f"{name}.csv")) as f:
        r = csv.DictReader(f)
        rows = list(r)
    return {k: np.array([float(x[k]) for x in rows]) for k in rows[0]}


def test_step_metrics_first_order():
    tau = 1e-3
    t = np.arange(0, 0.02, 1e-6)
    y = 1.0 - np.exp(-t / tau)
    m = step_metrics(t, y, 0.0, 0.0, 1.0, band_pct=2.0, final_window=1e-3)
    assert m["rise_s"] == pytest.approx(tau * math.log(9.0), rel=1e-3)
    assert m["overshoot_pct"] == 0.0
    assert m["settle_s"] == pytest.approx(tau * math.log(50.0), rel=1e-3)
    assert abs(m["sse_pct"]) < 1e-3


def test_step_metrics_second_order_overshoot():
    zeta, wn = 0.5, 1000.0
    t = np.arange(0, 0.05, 1e-6)
    wd = wn * math.sqrt(1 - zeta**2)
    y = 1 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta / math.sqrt(1 - zeta**2) * np.sin(wd * t))
    m = step_metrics(t, y, 0.0, 0.0, 1.0)
    assert m["overshoot_pct"] == pytest.approx(100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta**2)),
                                               rel=1e-3)


def test_all_requirements_pass(results):
    reqs = read_requirements()
    assert len(reqs) >= 25
    ev = evaluate(reqs, results["metrics"])
    failed = [(e["id"], e["key"], e["value"], e["limit"]) for e in ev if e["result"] != "PASS"]
    assert not failed
    assert [r["result"] for r in results["requirements"]] == ["PASS"] * len(reqs)


def test_all_sil_scenarios_passed(results):
    assert len(results["tests"]) == 12
    assert all(r == "PASS" for _, r in results["tests"])


def test_gains_match_design(results):
    cfg = results["config"]
    g = gains(cfg)
    for k in ("kp_d", "ki_d", "kp_q", "ki_q", "kp_w", "ki_w"):
        assert cfg[k] == pytest.approx(g[k], rel=1e-4), k


@pytest.mark.parametrize("scenario,col,ref,y0,y1", [
    ("current_step_d", "id_true", "id_ref", 0.0, 10.0),
    ("current_step_q", "iq_true", "iq_ref", 0.0, 10.0),
    ("speed_step", "rpm_true", "rpm_ref", 3000.0, 3500.0),
])
def test_metrics_recomputed_from_csv(results, scenario, col, ref, y0, y1):
    d = load_csv(scenario)
    # step time: first logged sample whose reference reached the new value
    i = int(np.argmax(np.abs(d[ref] - y1) < 1e-3 * abs(y1)))
    if scenario == "speed_step":
        i = int(np.argmax(d[ref] > y0 + 1e-3))
    dt = d["t"][1] - d["t"][0]
    t_step = d["t"][i]
    m = step_metrics(d["t"], d[col], t_step, y0, y1)
    c = results["metrics"][scenario]
    # one logged sample of tolerance on times; overshoot from rounded CSV values
    assert m["rise_s"] == pytest.approx(c["rise_s"], abs=1.01 * dt)
    assert m["settle_s"] == pytest.approx(c["settle_s"], abs=2.01 * dt)
    assert m["overshoot_pct"] == pytest.approx(c["overshoot_pct"], abs=0.2)


def test_discrete_model_predicts_current_step(results):
    cfg = results["config"]
    d = discrete_current_step(cfg, "d")
    c = results["metrics"]["current_step_d"]
    # the 1 kHz design is faster than first order in sampled form (wc Ts = 0.31)
    assert d["rise_s"] < 2.2 / (2 * math.pi * cfg["current_bw_hz"])
    assert c["rise_s"] == pytest.approx(d["rise_s"], abs=cfg["ts"] * 1.01)


def test_load_dip_below_proportional_bound(results):
    cfg = results["config"]
    d = design(cfg)
    assert results["metrics"]["load_step"]["dip_pct"] < d["load_dip_p_only_pct"]


def test_observer_error_profile(results):
    ob = results["metrics"]["observer"]
    speeds = sorted(int(k.split("_")[-1]) for k in ob if k.startswith("rms_deg_") and k[8:].isdigit())
    assert speeds[0] == 1000 and speeds[-1] == 14000
    assert ob["worst_rms_deg"] == pytest.approx(max(ob[f"rms_deg_{s}"] for s in speeds if s >= 2000),
                                                rel=1e-4)
    # modulation index grows with speed (back-EMF), below the 0.96 limit
    ms = [ob[f"m_{s}"] for s in speeds]
    assert all(b > a for a, b in zip(ms, ms[1:]))
    assert ms[-1] <= results["config"]["m_max"]
