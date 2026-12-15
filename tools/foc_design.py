#!/usr/bin/env python3
"""FOC loop design numbers from the controller configuration.

Recomputes what lib/foc/src/foc_ctrl.c (foc_design) derives from the
motor parameters, plus the numbers the firmware does not need but the
documentation quotes: continuous crossover and phase margin with the
computation delay, a discrete-time prediction of the current step, the
speed-loop margins and the proportional-only load-dip estimate.

usage: foc_design.py <metrics.json>   (reads its "config" section)
       or import design(cfg) from tools/analyze_foc.py and the pytest suite
"""

from __future__ import annotations

import json
import math
import sys

import numpy as np


def gains(cfg: dict) -> dict:
    """Pole-zero cancellation current PI and speed PI, as foc_design()."""
    wc = 2.0 * math.pi * cfg["current_bw_hz"]
    ww = 2.0 * math.pi * cfg["speed_bw_hz"]
    kt = 1.5 * cfg["pp"] * cfg["lambda"]
    kp_w = ww * cfg["j"] / kt
    return {
        "kp_d": wc * cfg["ld"], "ki_d": wc * cfg["rs"],
        "kp_q": wc * cfg["lq"], "ki_q": wc * cfg["rs"],
        "kp_w": kp_w, "ki_w": kp_w * ww / cfg["speed_zero_ratio"],
        "kt": kt,
    }


def step_metrics(t, y, t_step, y0, y1, band_pct=2.0, final_window=None):
    """Same definitions as foc_sil_step() in tests/foc_sil/src/foc_sil_common.c."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    dy = y1 - y0
    sel = t >= t_step
    t, y = t[sel], y[sel]
    prog = (y - y0) / dy
    i10 = np.argmax(prog >= 0.1) if np.any(prog >= 0.1) else None
    i90 = np.argmax(prog >= 0.9) if np.any(prog >= 0.9) else None
    out_band = np.abs(y - y1) > abs(dy) * band_pct / 100.0
    settle = t[np.nonzero(out_band)[0][-1]] if np.any(out_band) else t_step
    peak = y0
    for v in y:
        if (v - peak) * dy > 0.0:
            peak = v
    res = {
        "rise_s": float(t[i90] - t[i10]) if i10 is not None and i90 is not None else -1.0,
        "t90_s": float(t[i90] - t_step) if i90 is not None else -1.0,
        "overshoot_pct": max(0.0, (peak - y1) / dy * 100.0),
        "settle_s": float(settle - t_step),
    }
    if final_window is not None:
        tail = t >= t[-1] - final_window
        res["sse_pct"] = float(np.mean(y1 - y[tail]) / abs(dy) * 100.0)
    return res


def discrete_current_step(cfg: dict, axis: str = "d", n: int = 200) -> dict:
    """Current step of the sampled loop: exact ZOH plant, one period of
    computation delay (the duty computed after sample k is applied from
    k+1), PI with v = kp e + sum(ki Ts e). Back-EMF and decoupling are
    left out (locked rotor / decoupled)."""
    g = gains(cfg)
    ts = cfg["ts"]
    L = cfg["ld"] if axis == "d" else cfg["lq"]
    r = cfg["rs"]
    kp, ki = g[f"kp_{axis}"], g[f"ki_{axis}"]
    a = math.exp(-r * ts / L)
    bgain = (1.0 - a) / r
    i = 0.0
    integ = 0.0
    v_prev = 0.0
    t, y = [], []
    for k in range(n):
        t.append(k * ts)
        y.append(i)
        e = 1.0 - i
        integ += ki * ts * e
        v = kp * e + integ
        i = a * i + bgain * v_prev
        v_prev = v
    m = step_metrics(t, y, 0.0, 0.0, 1.0)
    z = np.roots([1.0, -1.0, 2.0 * math.pi * cfg["current_bw_hz"] * ts])
    m["poles_approx"] = [complex(p) for p in z]
    return m


def margins(num_fn, w=None):
    """Gain-crossover frequency [Hz] and phase margin [deg] of L(jw)."""
    if w is None:
        w = np.logspace(0, 6, 200000)
    L = num_fn(1j * w)
    mag = np.abs(L)
    idx = np.nonzero((mag[:-1] >= 1.0) & (mag[1:] < 1.0))[0]
    if len(idx) == 0:
        return float("nan"), float("nan")
    k = idx[0]
    ph = np.degrees(np.unwrap(np.angle(L)))[k]
    return float(w[k] / (2 * math.pi)), float(180.0 + ph)


def design(cfg: dict) -> dict:
    g = gains(cfg)
    ts = cfg["ts"]
    wc = 2.0 * math.pi * cfg["current_bw_hz"]
    tw = ts * cfg["speed_div"]
    out = {
        "kp_d_V_per_A": g["kp_d"], "ki_d_V_per_As": g["ki_d"],
        "kp_q_V_per_A": g["kp_q"], "ki_q_V_per_As": g["ki_q"],
        "kp_w_A_per_rad_s": g["kp_w"], "ki_w_A_per_rad": g["ki_w"],
        "kt_nm_per_a": g["kt"],
        "current_tau_d_s": cfg["ld"] / cfg["rs"],
        "current_tau_q_s": cfg["lq"] / cfg["rs"],
        "wc_ts": wc * ts,
        "current_rise_first_order_s": 2.2 / wc,
        "speed_loop_hz": 1.0 / tw,
    }
    # continuous current loop: wc/s with 1.5 Ts delay (computation + PWM hold)
    f_c, pm_c = margins(lambda s: wc / s * np.exp(-1.5 * ts * s))
    out["current_crossover_hz"] = f_c
    out["current_pm_deg"] = pm_c
    dd = discrete_current_step(cfg, "d")
    out["current_d_rise_discrete_s"] = dd["rise_s"]
    out["current_d_overshoot_discrete_pct"] = dd["overshoot_pct"]
    out["current_d_settle_discrete_s"] = dd["settle_s"]
    p = dd["poles_approx"][0]
    out["current_pole_abs"] = abs(p)
    out["current_pole_re"] = p.real
    out["current_pole_im"] = abs(p.imag)

    # speed loop: PI * Kt/(J s + B) * current loop (first order, wc) * delay 1.5 Tw
    kt, j, b = g["kt"], cfg["j"], cfg["b"]
    f_w, pm_w = margins(lambda s: (g["kp_w"] + g["ki_w"] / s) * kt / (j * s + b)
                        / (1.0 + s / wc) * np.exp(-1.5 * tw * s))
    out["speed_crossover_hz"] = f_w
    out["speed_pm_deg"] = pm_w

    # load step: proportional path only, upper bound of the dip
    if "load_nm" in cfg:
        dw = cfg["load_nm"] / (kt * g["kp_w"])
        out["load_dip_p_only_rpm"] = dw * 60.0 / (2 * math.pi)
        out["load_dip_p_only_pct"] = out["load_dip_p_only_rpm"] / cfg["load_rpm"] * 100.0

    # voltage limit: linear SVPWM range and the speed it allows at no load
    vbus = cfg.get("vbus", 18.0)
    v_lin = vbus / math.sqrt(3.0)
    out["v_linear_max_v"] = v_lin
    out["v_limit_v"] = cfg["m_max"] * v_lin
    we = out["v_limit_v"] / cfg["lambda"]
    out["no_load_rpm_at_limit"] = we / cfg["pp"] * 60.0 / (2 * math.pi)
    return out


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    cfg = json.load(open(argv[1]))["config"]
    for k, v in design(cfg).items():
        print(f"{k:34s} {v:.6g}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
