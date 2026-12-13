#!/usr/bin/env python3
"""Turn the SIL suite's stdout into results/: per-scenario CSV logs,
metrics (JSON + Markdown), design-vs-simulation comparison, plots and a GIF.

usage: analyze_sil.py <sil_stdout.txt> <results_dir> [--no-gif]
"""
import csv
import json
import math
import os
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design  # noqa: E402

# categorical slots 1-3 + neutral reference (dataviz reference palette, light mode)
C_REF = "#8a8a8a"
C1 = "#257de0"  # blue
C2 = "#f47230"  # orange
C3 = "#00b894"  # aqua
TEXT = "#333333"

plt.rcParams.update({
    "figure.dpi": 110,
    "font.size": 9,
    "axes.edgecolor": "#bbbbbb",
    "axes.labelcolor": TEXT,
    "axes.grid": True,
    "grid.color": "#e6e6e6",
    "grid.linewidth": 0.8,
    "xtick.color": TEXT,
    "ytick.color": TEXT,
    "lines.linewidth": 2.0,
    "legend.frameon": False,
    "axes.spines.top": False,
    "axes.spines.right": False,
})


def parse(path):
    cfg, data, hdr, cmetrics, tests = {}, {}, {}, {}, []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if line.startswith("@cfg,"):
                _, k, v = line.split(",", 2)
                cfg[k] = float(v)
            elif line.startswith("@csvhdr,"):
                parts = line.split(",")
                hdr[parts[1]] = parts[2:]
                data[parts[1]] = []
            elif line.startswith("@csv,"):
                parts = line.split(",")
                data[parts[1]].append([float(x) for x in parts[2:]])
            elif line.startswith("@metric,"):
                _, sc, k, v = line.split(",", 3)
                cmetrics.setdefault(sc, {})[k] = float(v)
            else:
                m = re.match(r"^-? ?(PASS|FAIL|SKIP) - \[(\S+)\]", line)
                if m:
                    tests.append((m.group(2), m.group(1)))
    frames = {}
    for name, rows in data.items():
        arr = np.array(rows)
        frames[name] = {col: arr[:, i] for i, col in enumerate(hdr[name])}
    return cfg, frames, cmetrics, tests


def write_csvs(frames, outdir):
    os.makedirs(outdir, exist_ok=True)
    for name, fr in frames.items():
        cols = list(fr.keys())
        with open(os.path.join(outdir, f"{name}.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(cols)
            for k in range(len(fr["t"])):
                w.writerow([f"{fr[c][k]:.6g}" for c in cols])


def first_time(fr, mask, t0=0.0):
    idx = np.where(mask & (fr["t"] >= t0))[0]
    return float(fr["t"][idx[0]]) if len(idx) else float("nan")


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def compute_metrics(cfg, fr):
    m = {}
    # large speed steps: 0 -> 120 rpm at t = 0.1 s
    for name in ["speed_step", "speed_step_pi_no_aw", "speed_step_pi_aw", "speed_step_2dof_aw"]:
        f = fr[name]
        sm = design.step_metrics(f["t"], f["rpm"], 0.1, 0.0, 120.0, 2.0, 0.2)
        sm["peak_current_a"] = float(np.max(np.abs(f["i_true"])))
        w = f["t"] >= 0.1
        sm["current_tracking_rms_a"] = rms(f["i_ref"][w] - f["i_true"][w])
        sm["observer_error_rms_a"] = rms(f["i_hat"][w] - f["i_true"][w])
        sm["speed_est_error_rms_rpm"] = rms(f["rpm_est"][w] - f["rpm"][w])
        m[name] = sm

    # small step 100 -> 110 rpm at t = 0.1 s, vs the design model
    f = fr["speed_step_small"]
    sim = design.step_metrics(f["t"], f["rpm"], 0.1, 100.0, 110.0, 5.0, 0.2)
    t = f["t"]
    y_des = design.speed_step_design(cfg, t, 0.1, 100.0, 110.0)
    des = design.step_metrics(t, y_des, 0.1, 100.0, 110.0, 5.0, 0.2)
    m["speed_step_small"] = {"sim": sim, "design": des}

    # load step at t = 0.1 s while running at 120 rpm
    f = fr["load_step"]
    target = 120.0
    after = f["t"] >= 0.1
    k_min = np.argmin(np.where(after, f["rpm"], np.inf))
    outside = np.where(after & (np.abs(f["rpm"] - target) > 0.02 * target))[0]
    pre = (f["t"] < 0.1) & (f["t"] >= 0.0)
    post = f["t"] >= f["t"][-1] - 0.1
    m["load_step"] = {
        "load_mnm": float(np.max(f["load_mnm"])),
        "dip_pct": float((target - f["rpm"][k_min]) / target * 100.0),
        "t_dip_s": float(f["t"][k_min] - 0.1),
        "recovery_s": float(f["t"][outside[-1]] - 0.1) if len(outside) else 0.0,
        "current_before_a": float(np.mean(f["i_true"][pre])),
        "current_after_a": float(np.mean(f["i_true"][post])),
        "sse_after_pct": float(np.mean(target - f["rpm"][post]) / target * 100.0),
    }

    # current step 0 -> 0.8 A with the rotor locked, at t = 0.01 s (10 kHz log)
    f = fr["current_step"]
    sim = design.step_metrics(f["t"], f["i_true"], 0.01, 0.0, 0.8, 5.0, 0.02)
    tt = f["t"]
    i_des = design.current_step_design(cfg, tt - 0.01, 0.8)
    des = design.step_metrics(tt, i_des, 0.01, 0.0, 0.8, 5.0, 0.02)
    ss = tt >= 0.02
    m["current_step"] = {
        "sim": sim,
        "design": des,
        "tracking_rms_a_steady": rms(f["i_ref"][ss] - f["i_true"][ss]),
        "observer_error_rms_a": rms(f["i_hat"][tt >= 0.01] - f["i_true"][tt >= 0.01]),
    }

    # faults
    f = fr["overcurrent"]
    t_trip = first_time(f, (f["faults"].astype(int) & 0x01) > 0)
    m["overcurrent"] = {
        "command_at_s": 0.005,
        "trip_latency_s": t_trip - 0.005,
        "peak_current_a": float(np.max(f["i_true"])),
        "current_zero_after_trip_s": first_time(f, np.abs(f["i_true"]) < 1e-6, t_trip) - t_trip,
    }
    f = fr["stall"]
    m["stall"] = {"trip_after_cmd_s": first_time(f, (f["faults"].astype(int) & 0x02) > 0) - 0.01}
    f = fr["undervoltage"]
    m["undervoltage"] = {
        "trip_after_drop_s": first_time(f, (f["faults"].astype(int) & 0x04) > 0) - 0.02
    }
    f = fr["can_timeout"]
    t_to = first_time(f, (f["faults"].astype(int) & 0x10) > 0)
    # last CAN command: 30 frames at 20 ms, first at t ~ 0
    m["can_timeout"] = {
        "trip_time_s": t_to,
        "rpm_at_trip": float(np.interp(t_to, f["t"], f["rpm"])),
        "rpm_end": float(f["rpm"][-1]),
    }
    return m


def fmt(x, unit="", nd=1, scale=1.0):
    if x is None or (isinstance(x, float) and math.isnan(x)):
        return "n/a"
    v = x * scale
    if abs(v) < 0.5 * 10.0 ** (-nd):
        v = 0.0  # avoid "-0.00"
    return f"{v:.{nd}f}{unit}"


def write_markdown(cfg, dsum, m, cmetrics, tests, path):
    L = []
    L.append("# SIL results (native_sim, nominal plant parameters)\n")
    L.append("Generated by `tools/run_sil.sh` -> `tools/analyze_sil.py` from "
             "`results/raw/sil_stdout.txt`. Logs: `results/sil/*.csv`. "
             "These are simulation results, not hardware measurements.\n")
    n_pass = sum(1 for _, r in tests if r == "PASS")
    L.append(f"SIL test cases: {n_pass}/{len(tests)} passed.\n")

    L.append("## Speed step 0 -> 120 rpm (output shaft)\n")
    L.append("| Controller | Rise 10-90 % | Overshoot | Settling (2 %) | Steady-state error | "
             "Peak current | Current-loop tracking RMS |")
    L.append("|---|---|---|---|---|---|---|")
    rows = [
        ("PI, no anti-windup (baseline)", "speed_step_pi_no_aw"),
        ("PI, back-calculation anti-windup", "speed_step_pi_aw"),
        ("2-DOF PI (b = 0.5) + back-calculation (default)", "speed_step"),
    ]
    for label, k in rows:
        s = m[k]
        L.append(f"| {label} | {fmt(s['rise_s'], ' ms', 0, 1e3)} | "
                 f"{fmt(s['overshoot_pct'], ' %', 1)} | {fmt(s['settle_s'], ' ms', 0, 1e3)} | "
                 f"{fmt(s['sse_pct'], ' %', 2)} | {fmt(s['peak_current_a'], ' A', 2)} | "
                 f"{fmt(s['current_tracking_rms_a'], ' mA', 0, 1e3)} |")
    s = m["speed_step"]
    L.append("")
    L.append(f"Default controller during the step: current-observer error RMS "
             f"{fmt(s['observer_error_rms_a'], ' mA', 0, 1e3)}, encoder speed-estimate error RMS (incl. estimator lag) "
             f"{fmt(s['speed_est_error_rms_rpm'], ' rpm', 2)}.\n")

    L.append("## Design vs simulation\n")
    L.append("| Response | Metric | Design model | SIL |")
    L.append("|---|---|---|---|")
    cs = m["current_step"]
    L.append(f"| Current step 0 -> 0.8 A (locked rotor) | rise 10-90 % | "
             f"{fmt(cs['design']['rise_s'], ' ms', 2, 1e3)} | {fmt(cs['sim']['rise_s'], ' ms', 2, 1e3)} |")
    L.append(f"| | overshoot | {fmt(cs['design']['overshoot_pct'], ' %', 1)} | "
             f"{fmt(cs['sim']['overshoot_pct'], ' %', 1)} |")
    L.append(f"| | settling (5 %) | {fmt(cs['design']['settle_s'], ' ms', 2, 1e3)} | "
             f"{fmt(cs['sim']['settle_s'], ' ms', 2, 1e3)} |")
    ss = m["speed_step_small"]
    L.append(f"| Speed step 100 -> 110 rpm | rise 10-90 % | {fmt(ss['design']['rise_s'], ' ms', 0, 1e3)} | "
             f"{fmt(ss['sim']['rise_s'], ' ms', 0, 1e3)} |")
    L.append(f"| | overshoot | {fmt(ss['design']['overshoot_pct'], ' %', 1)} | "
             f"{fmt(ss['sim']['overshoot_pct'], ' %', 1)} |")
    L.append(f"| | settling (5 %) | {fmt(ss['design']['settle_s'], ' ms', 0, 1e3)} | "
             f"{fmt(ss['sim']['settle_s'], ' ms', 0, 1e3)} |")
    L.append("")
    L.append(f"Current tracking RMS error in steady state (locked rotor, 0.8 A): "
             f"{fmt(cs['tracking_rms_a_steady'], ' mA', 1, 1e3)}; observer error RMS after the step: "
             f"{fmt(cs['observer_error_rms_a'], ' mA', 1, 1e3)}.\n")

    L.append("## Loop design\n")
    L.append("| Quantity | Value |")
    L.append("|---|---|")
    L.append(f"| Current PI kp, ki | {dsum['kp_i_V_per_A']:.3f} V/A, {dsum['ki_i_V_per_As']:.0f} V/(A s) |")
    L.append(f"| Speed PI kp, ki (motor shaft) | {dsum['kp_w_A_per_rad_s'] * 1e3:.3f} mA/(rad/s), "
             f"{dsum['ki_w_A_per_rad'] * 1e3:.1f} mA/rad |")
    L.append(f"| Current loop crossover / phase margin, ideal | "
             f"{dsum['current_crossover_hz_ideal']:.0f} Hz / {dsum['current_pm_deg_ideal']:.0f} deg |")
    L.append(f"| ... with PWM latency, ZOH and RC filter | "
             f"{dsum['current_crossover_hz_with_delays']:.0f} Hz / {dsum['current_pm_deg_with_delays']:.0f} deg |")
    L.append(f"| Speed loop crossover / phase margin, ideal | "
             f"{dsum['speed_crossover_hz_ideal']:.1f} Hz / {dsum['speed_pm_deg_ideal']:.0f} deg |")
    L.append(f"| ... with speed-estimate window, ZOH and current loop | "
             f"{dsum['speed_crossover_hz_with_delays']:.1f} Hz / {dsum['speed_pm_deg_with_delays']:.0f} deg |")
    L.append(f"| Current / speed bandwidth ratio | {dsum['bandwidth_ratio']:.0f} |")
    L.append("")

    L.append("## Disturbance and protection\n")
    ld = m["load_step"]
    L.append("| Scenario | Result |")
    L.append("|---|---|")
    L.append(f"| Load step {ld['load_mnm']:.1f} mN m at the motor shaft (120 rpm) | dip "
             f"{fmt(ld['dip_pct'], ' %', 1)} after {fmt(ld['t_dip_s'], ' ms', 0, 1e3)}, back within 2 % after "
             f"{fmt(ld['recovery_s'], ' ms', 0, 1e3)}; current {ld['current_before_a']:.2f} -> "
             f"{ld['current_after_a']:.2f} A |")
    oc = m["overcurrent"]
    L.append(f"| Over-current (open-loop duty 0.6, locked rotor) | trip "
             f"{fmt(oc['trip_latency_s'], ' ms', 1, 1e3)} after the command, peak "
             f"{fmt(oc['peak_current_a'], ' A', 2)} (DRV8871 I_TRIP model 2.13 A), current zero "
             f"{fmt(oc['current_zero_after_trip_s'], ' ms', 1, 1e3)} after trip |")
    L.append(f"| Stall (60 rpm command, locked rotor) | trip {fmt(m['stall']['trip_after_cmd_s'], ' ms', 0, 1e3)} after the command (threshold 500 ms) |")
    L.append(f"| Under-voltage (12 V -> 8 V) | trip {fmt(m['undervoltage']['trip_after_drop_s'], ' ms', 0, 1e3)} after the drop (2 ms filter + 5 ms persistence) |")
    ct = cmetrics.get("can_timeout", {})
    L.append(f"| CAN command watchdog (host stops sending) | trip "
             f"{fmt(ct.get('timeout_detect_s'), ' ms', 0, 1e3)} after the last frame (limit 200 ms); "
             f"motor coasts to {fmt(m['can_timeout']['rpm_end'], ' rpm', 2)} |")
    L.append(f"| CAN telemetry | {int(ct.get('telem_frames', 0))} TELEM frames in 0.6 s, last reported "
             f"{fmt(ct.get('telem_speed_rpm'), ' rpm', 1)} for an 80 rpm command |")
    L.append("")

    L.append("## SIL test cases\n")
    for name, r in tests:
        L.append(f"- {r}: `{name}`")
    L.append("")
    with open(path, "w") as f:
        f.write("\n".join(L))


def plot_speed_step(fr, path):
    f = fr["speed_step"]
    t = f["t"] * 1e3
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 5.2), sharex=True)
    ax[0].plot(t, f["w_ref"], color=C_REF, linestyle="--", linewidth=1.5, label="reference")
    ax[0].plot(t, f["rpm_est"], color=C2, linewidth=1.2, label="encoder estimate")
    ax[0].plot(t, f["rpm"], color=C1, label="plant speed")
    ax[0].set_ylabel("output speed [rpm]")
    ax[0].legend(loc="lower right")
    ax[0].set_title("Speed step 0 -> 120 rpm (SIL, native_sim)", color=TEXT, loc="left")
    ax[1].plot(t, f["i_ref"], color=C_REF, linestyle="--", linewidth=1.5, label="current reference")
    ax[1].plot(t, f["i_hat"], color=C2, linewidth=1.2, label="observer estimate")
    ax[1].plot(t, f["i_true"], color=C1, label="plant current")
    ax[1].set_ylabel("armature current [A]")
    ax[1].set_xlabel("time [ms]")
    ax[1].legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_baselines(fr, path):
    fig, ax = plt.subplots(figsize=(7.5, 3.6))
    f = fr["speed_step_pi_no_aw"]
    ax.plot(f["t"] * 1e3, f["w_ref"], color=C_REF, linestyle="--", linewidth=1.5, label="reference")
    for name, c, lab in [("speed_step_pi_no_aw", C2, "PI, no anti-windup"),
                         ("speed_step_pi_aw", C3, "PI + back-calculation"),
                         ("speed_step", C1, "2-DOF PI + back-calculation")]:
        f = fr[name]
        ax.plot(f["t"] * 1e3, f["rpm"], color=c, label=lab)
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("output speed [rpm]")
    ax.set_title("Anti-windup and setpoint weighting (current limit 1.5 A active)", color=TEXT, loc="left")
    ax.legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_design_vs_sim(cfg, fr, path):
    fig, ax = plt.subplots(1, 2, figsize=(9.0, 3.4))
    f = fr["current_step"]
    t = f["t"]
    ax[0].plot((t - 0.01) * 1e3, design.current_step_design(cfg, t - 0.01, 0.8), color=C_REF,
               linestyle="--", linewidth=1.5, label="design (1st order, 400 Hz)")
    ax[0].plot((t - 0.01) * 1e3, f["i_true"], color=C1, label="SIL plant current")
    ax[0].set_xlim(-1, 6)
    ax[0].set_xlabel("time after step [ms]")
    ax[0].set_ylabel("current [A]")
    ax[0].set_title("Current step, locked rotor", color=TEXT, loc="left")
    ax[0].legend(loc="lower right")
    f = fr["speed_step_small"]
    t = f["t"]
    ax[1].plot((t - 0.1) * 1e3, design.speed_step_design(cfg, t, 0.1, 100.0, 110.0), color=C_REF,
               linestyle="--", linewidth=1.5, label="design model")
    ax[1].plot((t - 0.1) * 1e3, f["rpm"], color=C1, label="SIL plant speed")
    ax[1].set_xlim(-20, 300)
    ax[1].set_xlabel("time after step [ms]")
    ax[1].set_ylabel("output speed [rpm]")
    ax[1].set_title("Speed step 100 -> 110 rpm", color=TEXT, loc="left")
    ax[1].legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_load_step(fr, path):
    f = fr["load_step"]
    t = f["t"] * 1e3
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 4.6), sharex=True)
    ax[0].plot(t, f["w_ref"], color=C_REF, linestyle="--", linewidth=1.5, label="reference")
    ax[0].plot(t, f["rpm"], color=C1, label="plant speed")
    ax[0].set_ylabel("output speed [rpm]")
    ax[0].legend(loc="lower right")
    ax[0].set_title("Load-torque step at t = 100 ms", color=TEXT, loc="left")
    ax[1].plot(t, f["i_true"], color=C1, label="plant current")
    ax[1].set_ylabel("current [A]")
    ax[1].set_xlabel("time [ms]")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_faults(fr, path):
    fig, ax = plt.subplots(1, 2, figsize=(9.0, 3.4))
    f = fr["overcurrent"]
    ax[0].plot(f["t"] * 1e3, f["i_true"], color=C1, label="plant current")
    ax[0].plot(f["t"] * 1e3, f["i_hat"], color=C2, linewidth=1.2, label="observer estimate")
    ax[0].plot(f["t"] * 1e3, f["i_bus"], color=C3, linewidth=1.2, label="measured supply current")
    ax[0].axhline(1.8, color=C_REF, linestyle="--", linewidth=1.2)
    ax[0].text(0.5, 1.85, "software limit 1.8 A", color=TEXT, fontsize=8)
    ax[0].set_xlim(0, 15)
    ax[0].set_xlabel("time [ms]")
    ax[0].set_ylabel("current [A]")
    ax[0].set_title("Over-current trip (locked rotor)", color=TEXT, loc="left")
    ax[0].legend(loc="upper right", fontsize=7)
    f = fr["can_timeout"]
    ax[1].plot(f["t"] * 1e3, f["rpm"], color=C1, label="plant speed")
    t_to = first_time(f, (f["faults"].astype(int) & 0x10) > 0)
    ax[1].axvline(t_to * 1e3, color=C_REF, linestyle="--", linewidth=1.2)
    ax[1].text(t_to * 1e3 + 40, 55, "watchdog trip,\nbridge coasts", color=TEXT, fontsize=8)
    ax[1].set_xlabel("time [ms]")
    ax[1].set_ylabel("output speed [rpm]")
    ax[1].set_title("CAN commands stop at ~600 ms", color=TEXT, loc="left")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def make_gif(fr, path):
    from matplotlib.animation import FuncAnimation, PillowWriter

    f = fr["speed_step"]
    t = f["t"] * 1e3
    fig, ax = plt.subplots(2, 1, figsize=(6.4, 4.4), sharex=True)
    ax[0].plot(t, f["w_ref"], color=C_REF, linestyle="--", linewidth=1.5, label="reference")
    (l_w,) = ax[0].plot([], [], color=C1, label="plant speed")
    ax[0].set_ylim(-5, 135)
    ax[0].set_ylabel("speed [rpm]")
    ax[0].legend(loc="lower right")
    ax[0].set_title("SIL speed step, native_sim (simulation)", color=TEXT, loc="left")
    ax[1].plot(t, f["i_ref"], color=C_REF, linestyle="--", linewidth=1.5, label="current reference")
    (l_i,) = ax[1].plot([], [], color=C1, label="plant current")
    ax[1].set_ylim(-0.2, 1.7)
    ax[1].set_xlim(t[0], t[-1])
    ax[1].set_ylabel("current [A]")
    ax[1].set_xlabel("time [ms]")
    ax[1].legend(loc="upper right")
    fig.tight_layout()
    frames = list(range(10, len(t), 10)) + [len(t)] * 10

    def update(k):
        l_w.set_data(t[:k], f["rpm"][:k])
        l_i.set_data(t[:k], f["i_true"][:k])
        return l_w, l_i

    anim = FuncAnimation(fig, update, frames=frames, blit=True)
    anim.save(path, writer=PillowWriter(fps=20))
    plt.close(fig)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    src, out = sys.argv[1], sys.argv[2]
    cfg, frames, cmetrics, tests = parse(src)
    if not frames:
        print("no CSV data found (build with CONFIG_SIL_CSV=y)", file=sys.stderr)
        return 1
    write_csvs(frames, os.path.join(out, "sil"))
    m = compute_metrics(cfg, frames)
    dsum = design.design_summary(cfg)
    with open(os.path.join(out, "metrics.json"), "w") as f:
        json.dump({"config": cfg, "design": dsum, "metrics": m,
                   "c_side_metrics": cmetrics, "tests": tests}, f, indent=2)
    write_markdown(cfg, dsum, m, cmetrics, tests, os.path.join(out, "metrics.md"))
    pdir = os.path.join(out, "plots")
    os.makedirs(pdir, exist_ok=True)
    plot_speed_step(frames, os.path.join(pdir, "speed_step.png"))
    plot_baselines(frames, os.path.join(pdir, "antiwindup_baselines.png"))
    plot_design_vs_sim(cfg, frames, os.path.join(pdir, "design_vs_sim.png"))
    plot_load_step(frames, os.path.join(pdir, "load_step.png"))
    plot_faults(frames, os.path.join(pdir, "faults.png"))
    if "--no-gif" not in sys.argv:
        make_gif(frames, os.path.join(out, "speed_step.gif"))
    print(open(os.path.join(out, "metrics.md")).read())
    return 0


if __name__ == "__main__":
    sys.exit(main())
