#!/usr/bin/env python3
"""Controller design calculations for the cascaded current/speed loops.

All functions take the configuration dictionary printed by the SIL suite
("@cfg,<name>,<value>" lines), so the numbers here always match the
firmware defaults that were actually simulated.

Design model (continuous time, small signal):
  current loop : P_i(s) = 1 / (L s + R)  (back-EMF cancelled by feed-forward)
                 C_i(s) = kp_i + ki_i / s,  kp_i = L wci, ki_i = R wci
                 -> closed loop 1 / (s / wci + 1)
  speed loop   : P_w(s) = Kt / (J s + b) at the motor shaft
                 C_w: u = kp_w (b_sp r - y) + ki_w * int(r - y)
                 kp_w = J wcs / Kt, ki_w = kp_w * zero_ratio * wcs
Delays that the design model ignores but the margins below include:
  current loop : PWM update latency (50 us), ZOH (Ts/2), RC sense filter
  speed loop   : moving-window speed estimate (N Ts_w / 2), ZOH (Ts_w / 2),
                 closed current loop
"""
import math

import numpy as np

ACT_DELAY_S = 50e-6  # plant act_delay (PWM preload + compute), see sim/plant


def current_open_loop(cfg, w, with_delays=True):
    s = 1j * w
    c = cfg["kp_i"] + cfg["ki_i"] / s
    p = 1.0 / (cfg["l"] * s + cfg["r"])
    loop = c * p
    if with_delays:
        td = ACT_DELAY_S + cfg["ts"] / 2.0
        loop = loop * np.exp(-s * td) / (cfg["tau_f"] * s + 1.0)
    return loop


def speed_open_loop(cfg, w, with_delays=True):
    s = 1j * w
    wci = 2 * math.pi * cfg["current_bw_hz"]
    c = cfg["kp_w"] + cfg["ki_w"] / s
    p = cfg["kt"] / (cfg["j"] * s + cfg["b"])
    loop = c * p
    if with_delays:
        ts_w = cfg["ts"] * cfg["speed_div"]
        n = cfg["enc_window"]
        x = w * n * ts_w / 2.0
        ma = np.exp(-1j * x) * np.sinc(x / math.pi)  # moving average over n samples
        loop = loop * ma * np.exp(-s * ts_w / 2.0) / (s / wci + 1.0)
    return loop


def margins(loop_fn, cfg, w_lo, w_hi, with_delays=True):
    """Gain crossover [Hz] and phase margin [deg] from a dense log sweep."""
    w = np.logspace(math.log10(w_lo), math.log10(w_hi), 200000)
    mag = np.abs(loop_fn(cfg, w, with_delays))
    idx = np.where(np.diff(np.sign(mag - 1.0)) != 0)[0]
    if len(idx) == 0:
        return float("nan"), float("nan")
    k = idx[0]
    wc = w[k]
    ph = np.angle(loop_fn(cfg, np.array([wc]), with_delays))[0]
    pm = 180.0 + math.degrees(ph)
    while pm > 180.0:
        pm -= 360.0
    return wc / (2 * math.pi), pm


def current_step_design(cfg, t, i_step):
    """Ideal first-order closed current loop."""
    wci = 2 * math.pi * cfg["current_bw_hz"]
    return i_step * (1.0 - np.exp(-wci * np.clip(t, 0.0, None)))


def speed_step_design(cfg, t, t_step, r0, r1):
    """Small-signal design model of the speed loop (rpm at the output).

    States: motor speed w, PI integrator I, armature current i (first-order
    closed current loop). Coulomb friction, quantisation and delays are not
    in this model; the SIL plant has all of them.
    """
    gear = cfg["gear"]
    k = 2 * math.pi * gear / 60.0  # output rpm -> motor rad/s
    kp, ki, bsp = cfg["kp_w"], cfg["ki_w"], cfg["speed_sp_weight"]
    kt, j, b = cfg["kt"], cfg["j"], cfg["b"]
    wci = 2 * math.pi * cfg["current_bw_hz"]
    w = r0 * k
    i = b * w / kt
    integ = i - kp * (bsp * w - w)
    out = np.empty_like(t)
    h = 1e-5
    tt = t[0]
    n_sub = max(1, int(round((t[1] - t[0]) / h)))
    h = (t[1] - t[0]) / n_sub

    def f(state, r):
        w_, integ_, i_ = state
        u = kp * (bsp * r - w_) + integ_
        return np.array([(kt * i_ - b * w_) / j, ki * (r - w_), wci * (u - i_)])

    x = np.array([w, integ, i])
    for n in range(len(t)):
        out[n] = x[0] / k
        for _ in range(n_sub):
            r = (r1 if tt >= t_step else r0) * k
            k1 = f(x, r)
            k2 = f(x + h / 2 * k1, r)
            k3 = f(x + h / 2 * k2, r)
            k4 = f(x + h * k3, r)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            tt += h
    return out


def step_metrics(t, y, t_step, y0, y1, band_pct, final_window_s):
    """Same definitions as tests/sil/src/sil_common.c."""
    t = np.asarray(t)
    y = np.asarray(y)
    dy = y1 - y0
    m = t >= t_step
    ts, ys = t[m], y[m]
    prog = (ys - y0) / dy
    i10 = np.argmax(prog >= 0.1) if np.any(prog >= 0.1) else None
    i90 = np.argmax(prog >= 0.9) if np.any(prog >= 0.9) else None
    rise = (ts[i90] - ts[i10]) if (i10 is not None and i90 is not None) else float("nan")
    peak = ys[np.argmax((ys - y0) * np.sign(dy))]
    overshoot = max(0.0, (peak - y1) / dy * 100.0)
    band = abs(dy) * band_pct / 100.0
    outside = np.where(np.abs(ys - y1) > band)[0]
    settle = (ts[outside[-1]] - t_step) if len(outside) else 0.0
    fw = ts >= t[-1] - final_window_s
    sse = float(np.mean(y1 - ys[fw]) / abs(y1) * 100.0)
    return {
        "rise_s": float(rise),
        "overshoot_pct": float(overshoot),
        "settle_s": float(settle),
        "sse_pct": sse,
    }


def design_summary(cfg):
    fci, pmi_ideal = margins(current_open_loop, cfg, 10.0, 1e6, with_delays=False)
    fci_d, pmi = margins(current_open_loop, cfg, 10.0, 1e6, with_delays=True)
    fcs, pms_ideal = margins(speed_open_loop, cfg, 0.1, 1e4, with_delays=False)
    fcs_d, pms = margins(speed_open_loop, cfg, 0.1, 1e4, with_delays=True)
    return {
        "kp_i_V_per_A": cfg["kp_i"],
        "ki_i_V_per_As": cfg["ki_i"],
        "kp_w_A_per_rad_s": cfg["kp_w"],
        "ki_w_A_per_rad": cfg["ki_w"],
        "current_crossover_hz_ideal": fci,
        "current_pm_deg_ideal": pmi_ideal,
        "current_crossover_hz_with_delays": fci_d,
        "current_pm_deg_with_delays": pmi,
        "speed_crossover_hz_ideal": fcs,
        "speed_pm_deg_ideal": pms_ideal,
        "speed_crossover_hz_with_delays": fcs_d,
        "speed_pm_deg_with_delays": pms,
        "bandwidth_ratio": cfg["current_bw_hz"] / cfg["speed_bw_hz"],
    }
