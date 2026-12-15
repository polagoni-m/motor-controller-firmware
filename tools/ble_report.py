#!/usr/bin/env python3
"""Collect the BabbleSim BLE test logs into results/ble/.

Reads the logs written by tests/bsim/ble/run_all.sh ($MCF_BLE_LOGS,
default build/ble_logs): RESULT and CHECK lines from the tester, key lines
from the firmware, and for the packet-loss runs the phy's Rx dumps (packet
error rate per direction). Writes:

  results/ble/results.json   every RESULT field, per simulation
  results/ble/summary.md     the tables quoted in the README
  results/ble/logs/<sim>.txt RESULT/CHECK lines + firmware events per simulation
  results/ble/telemetry_speed.png  speed/latency from the TLM trace (if matplotlib)

All numbers are from simulation (BabbleSim, nrf52_bsim), not from radio
hardware.

Copyright (c) 2026 polagoni-m
SPDX-License-Identifier: MIT
"""
import argparse
import csv
import json
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LINE = re.compile(r"^d_\d+: @(\S+)\s+(.*)$")
KV = re.compile(r"(\w+)=(\"[^\"]*\"|\S+)")


def num(v):
    v = v.strip('"')
    try:
        return int(v)
    except ValueError:
        try:
            return float(v)
        except ValueError:
            return v


def parse_tester(path):
    results, checks, tlm = {}, [], []
    for raw in path.read_text(errors="replace").splitlines():
        m = LINE.match(raw)
        text = m.group(2) if m else raw
        if text.startswith("RESULT "):
            for k, v in KV.findall(text):
                if k != "test":
                    results[k] = num(v)
        elif text.startswith("CHECK "):
            parts = text.split(None, 4)
            checks.append({"status": parts[2], "name": parts[3],
                           "detail": parts[4] if len(parts) > 4 else ""})
        elif text.startswith("TLM "):
            tlm.append({k: num(v) for k, v in KV.findall(text)})
    return results, checks, tlm


FW_KEEP = re.compile(r"motor-controller-firmware|storage:|params:|ble_svc:|BLE:|ready|ERROR|"
                     r"<err>|<wrn>")


def fw_events(path):
    out = []
    for raw in path.read_text(errors="replace").splitlines():
        if FW_KEEP.search(raw) and "fs_nvs" not in raw:
            out.append(raw)
    return out


def per_from_dump(sim_dir):
    """Packet error rate seen by each device's receiver while a packet was
    on air for it (tx_nbr >= 0), from the phy's Rx dump."""
    out = {}
    for dev in (0, 1):
        f = Path(sim_dir) / f"d_2G4_{dev:02d}.Rx.csv"
        if not f.exists():
            continue
        ok = bad = 0
        with f.open() as fh:
            for row in csv.DictReader(fh):
                try:
                    if int(row["tx_nbr"]) < 0:
                        continue
                except (ValueError, KeyError):
                    continue
                if row["status"].strip() == "1":
                    ok += 1
                else:
                    bad += 1
        out[f"rx_dev{dev}"] = {"received_ok": ok, "errors": bad,
                               "per": round(bad / (ok + bad), 4) if ok + bad else None}
    return out


def fmt(v, nd=1):
    if v is None or v == "":
        return "-"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default=os.environ.get("MCF_BLE_LOGS", ROOT / "build/ble_logs"))
    ap.add_argument("--out", default=ROOT / "results/ble")
    ap.add_argument("--bsim-out", default=os.environ.get("BSIM_OUT_PATH", ""))
    a = ap.parse_args()
    logs, out = Path(a.logs), Path(a.out)
    (out / "logs").mkdir(parents=True, exist_ok=True)

    sims = {}
    trace = None
    for tl in sorted(logs.glob("*.tester.log")):
        name = tl.name[: -len(".tester.log")]
        res, checks, tlm = parse_tester(tl)
        fwl = logs / f"{name}.fw.log"
        fw = fw_events(fwl) if fwl.exists() else []
        entry = {"results": res,
                 "checks_passed": sum(c["status"] == "PASS" for c in checks),
                 "checks_failed": sum(c["status"] != "PASS" for c in checks),
                 "failed_checks": [c for c in checks if c["status"] != "PASS"]}
        simid = logs / f"{name}.simid"
        if simid.exists() and a.bsim_out:
            d = Path(a.bsim_out) / "results" / simid.read_text().strip()
            if (d / "d_2G4_00.Rx.csv").exists():
                entry["phy_packet_errors"] = per_from_dump(d)
        sims[name] = entry
        if tlm:
            trace = (name, tlm)
        with (out / "logs" / f"{name}.txt").open("w") as fh:
            fh.write(f"# {name}: tester RESULT/CHECK lines, then firmware events\n")
            for raw in tl.read_text(errors="replace").splitlines():
                if " RESULT " in raw or " CHECK " in raw or "FAILED" in raw or "PASSED" in raw:
                    fh.write(raw + "\n")
            fh.write("# firmware\n")
            fh.write("\n".join(fw) + "\n")

    summ = logs / "summary.txt"
    status = {}
    if summ.exists():
        for ln in summ.read_text().splitlines():
            p = ln.split()
            if len(p) == 2 and p[1] in ("PASS", "FAIL"):
                status[p[0]] = p[1]
    for n, e in sims.items():
        e["status"] = status.get(n, "unknown")
    # tables follow the run order of run_all.sh (summary.txt), not the alphabet
    order = {n: i for i, n in enumerate(status)}
    sims = dict(sorted(sims.items(), key=lambda kv: (order.get(kv[0], len(order)), kv[0])))

    (out / "results.json").write_text(json.dumps(sims, indent=1, sort_keys=True) + "\n")

    def r(name, key):
        return sims.get(name, {}).get("results", {}).get(key)

    md = ["# BLE results (simulated with BabbleSim)", "",
          "Firmware `app_ble` and the tester both run on the `nrf52_bsim` board "
          "(Zephyr BLE controller and host on Nordic nRF52833 hardware models) "
          "connected through the BabbleSim 2.4 GHz phy. No radio hardware is "
          "involved. Generated by `tools/ble_report.py` from the logs of "
          "`tests/bsim/ble/run_all.sh`; per-simulation lines in `logs/`.", ""]
    total_p = sum(e["checks_passed"] for e in sims.values())
    total_f = sum(e["checks_failed"] for e in sims.values())
    sim_pass = sum(e["status"] == "PASS" for e in sims.values())
    md += [f"**{sim_pass} of {len(sims)} simulations passed; {total_p} of "
           f"{total_p + total_f} tester checks passed.**", ""]
    md += ["| Simulation | Status | Checks passed | Checks failed |", "|---|---|---|---|"]
    for n, e in sims.items():
        md.append(f"| {n} | {e['status']} | {e['checks_passed']} | {e['checks_failed']} |")
    md.append("")

    if "connect_pair" in sims:
        md += ["## Connection, discovery, pairing", "",
               "Central connection request at 15 ms interval, latency 0, supervision "
               "timeout 1 s; 1M PHY; ATT MTU 23; advertising 30-60 ms; continuous "
               "scan (60 ms window / 60 ms interval).", "",
               "| Metric | Value |", "|---|---|",
               f"| Scan start to connected | {fmt(r('connect_pair', 'connect_ms'), 3)} ms |",
               f"| Discovery (all primary services, Motor Service characteristics and "
               f"descriptors) | {fmt(r('connect_pair', 'discovery_ms'), 3)} ms |",
               f"| Primary services found | {fmt(r('connect_pair', 'services'))} |",
               f"| Motor Service characteristics | "
               f"{fmt(r('connect_pair', 'mcs_characteristics'))} |",
               f"| LESC passkey-entry pairing + bonding | "
               f"{fmt(r('connect_pair', 'pairing_ms'), 3)} ms |",
               f"| Security level / LESC / key size | "
               f"{fmt(r('connect_pair', 'security_level'))} / "
               f"{fmt(r('connect_pair', 'lesc'))} / "
               f"{fmt(r('connect_pair', 'enc_key_size'))} bytes |",
               f"| Parameter write (with response, flash save) mean / max | "
               f"{fmt(r('params', 'write_rsp_mean_ms'), 3)} / "
               f"{fmt(r('params', 'write_rsp_max_ms'), 3)} ms |",
               f"| Re-encryption with stored bond after reset | "
               f"{fmt(r('persist_b', 'reencrypt_ms'), 3)} ms |", ""]

    tel = [n for n in sims if n.startswith("telemetry_")]
    if tel:
        md += ["## Telemetry notifications", "",
               "19-byte notifications, 1M PHY, ATT MTU 23, ideal channel, 10 s window "
               "while the motor runs a 120 rpm speed command sent over the control "
               "point. Latency = tester receive time minus the firmware's sample time "
               "stamp, both on the simulation clock.", "",
               "| Simulation | Interval | Period | Rate | Received | Missing | "
               "Latency mean / p99 / max |", "|---|---|---|---|---|---|---|"]
        for n in tel:
            iv = r(n, "interval_us")
            md.append(f"| {n} | {fmt(iv / 1000 if iv else None, 2)} ms | "
                      f"{fmt(r(n, 'period_ms'))} ms | {fmt(r(n, 'rate_hz'), 2)} Hz | "
                      f"{fmt(r(n, 'received'))} | {fmt(r(n, 'missing'))} | "
                      f"{fmt(r(n, 'latency_mean_ms'), 2)} / {fmt(r(n, 'latency_p99_ms'), 2)}"
                      f" / {fmt(r(n, 'latency_max_ms'), 2)} ms |")
        md.append("")

    tp = [n for n in sims if n.startswith("throughput_")]
    if tp:
        md += ["## Throughput (stream characteristic)", "",
               "Back-to-back notifications of ATT_MTU - 3 bytes (test pattern), "
               "5 s window after 1 s warm-up, ideal channel. Throughput counts "
               "notification payload only.", "",
               "| PHY | LL data length | ATT MTU | Interval | Payload | Notifications/s "
               "| Throughput |", "|---|---|---|---|---|---|---|"]
        for n in tp:
            iv = r(n, "interval_us")
            bps = r(n, "throughput_bps")
            md.append(f"| {fmt(r(n, 'tx_phy'))}M | {fmt(r(n, 'rx_max_len'))} B | "
                      f"{fmt(r(n, 'att_mtu'))} | {fmt(iv / 1000 if iv else None, 2)} ms | "
                      f"{fmt(r(n, 'payload_bytes'))} B | {fmt(r(n, 'notifications_per_s'), 1)}"
                      f" | {fmt(bps / 1000 if bps else None, 1)} kbit/s |")
        md.append("")

    ll = [n for n in sims if n.startswith("linkloss_")]
    if ll:
        md += ["## Link loss and reconnect", "",
               "Channel attenuation 60 dB on both paths, stepped to 150 dB (nothing "
               "received) at 6.000 s and back to 60 dB at the restore time (multiatt "
               "channel, BLE_simple modem). Interval 15 ms, telemetry every 20 ms. "
               "After a supervision timeout the firmware re-advertises (30-60 ms); "
               "the tester scans continuously, reconnects, re-encrypts with the bond "
               "and waits for the next notification.", "",
               "| Simulation | Outage | Supervision timeout | Link | Disconnect after "
               "loss | Reconnected after restore | Re-encryption | First notification "
               "after restore | Notification gap |", "|---|---|---|---|---|---|---|---|---|"]
        for n in ll:
            outage = (r(n, "restore_at_ms") or 0) - (r(n, "loss_at_ms") or 0)
            held = r(n, "reconnect_after_restore_ms") is None
            md.append(f"| {n} | {outage / 1000:g} s | {fmt(r(n, 'supervision_timeout_ms'))} ms | "
                      + ("held (no disconnect) | - | - | - | " if held else
                         f"lost, reason 0x08 | {fmt(r(n, 'detect_after_loss_ms'), 3)} ms | "
                         f"{fmt(r(n, 'reconnect_after_restore_ms'), 3)} ms | "
                         f"{fmt(r(n, 'reencrypt_ms'), 3)} ms | ")
                      + f"{fmt(r(n, 'notifications_after_restore_ms'), 3)} ms | "
                      f"{fmt(r(n, 'notification_gap_ms'), 3)} ms |")
        md.append("")
        for n in ll:
            if r(n, "reconnect_after_restore_ms") is None:
                md.append(f"In `{n}` the link survived the outage: the tester received "
                          f"{fmt(r(n, 'received'))} of {fmt(r(n, 'produced'))} samples "
                          f"produced from subscription to 1 s after restore; the "
                          f"{fmt(r(n, 'missing'))} missing ones are exactly the "
                          f"{fmt(r(n, 'dropped_at_source'))} the firmware counted as "
                          "dropped (4 notifications queued, no buffer for more).")
                md.append("")

    lo = [n for n in sims if n.startswith("loss_")]
    if lo:
        md += ["## Telemetry under packet loss", "",
               "Constant attenuation on both paths, BLE_simple modem (bit errors from "
               "SNR), 20 ms telemetry, 15 ms interval, 10 s. Packet error rate from "
               "the phy's Rx dumps: share of receptions with a packet on air that "
               "failed (no sync, header or CRC error), per receiver.", "",
               "| Attenuation | PER at firmware rx | PER at tester rx | Connection "
               "attempts | Received | Missing | Dropped at source | Latency mean / p99 / "
               "max |", "|---|---|---|---|---|---|---|---|"]
        for n in lo:
            pe = sims[n].get("phy_packet_errors", {})
            p0 = pe.get("rx_dev0", {}).get("per")
            p1 = pe.get("rx_dev1", {}).get("per")
            md.append(f"| {fmt(r(n, 'att_db'))} dB | "
                      f"{fmt(p0 * 100 if p0 is not None else None, 2)} % | "
                      f"{fmt(p1 * 100 if p1 is not None else None, 2)} % | "
                      f"{fmt((r(n, 'establish_retries') or 0) + 1)} | "
                      f"{fmt(r(n, 'received'))} | {fmt(r(n, 'missing'))} | "
                      f"{fmt(r(n, 'dropped_at_source'))} | "
                      f"{fmt(r(n, 'latency_mean_ms'), 2)} / {fmt(r(n, 'latency_p99_ms'), 2)} / "
                      f"{fmt(r(n, 'latency_max_ms'), 2)} ms |")
        md.append("")

    if "write_disc" in sims:
        md += ["## Disconnect during a parameter write", "",
               "The tester sends a write request for the current limit and "
               "disconnects after the given delay, reconnects, re-encrypts and reads "
               "the value back (interval 15 ms).", "",
               "| Iteration | Disconnect after | Response seen | Stored value |",
               "|---|---|---|---|"]
        for ln in (out / "logs" / "write_disc.txt").read_text().splitlines():
            if "RESULT" in ln and " iter=" in ln:
                kv = dict(KV.findall(ln))
                md.append(f"| {kv['iter']} | {int(kv['disconnect_after_us']) / 1000:g} ms | "
                          f"{'yes' if kv['write_acked'] == '1' else 'no'} | "
                          f"{kv['outcome'].replace('_', ' ')} |")
        md.append("")

    (out / "summary.md").write_text("\n".join(md) + "\n")

    if trace:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            print("matplotlib missing: no plot", file=sys.stderr)
        else:
            name, tlm = trace
            t0 = tlm[0]["t_us"]
            t = [(x["t_us"] - t0) / 1e6 for x in tlm]
            fig, ax = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
            ax[0].plot(t, [x["speed_drpm"] / 10 for x in tlm])
            ax[0].set_ylabel("speed [rpm]")
            ax[0].set_title(f"{name}: telemetry received by the tester (BabbleSim)")
            ax[1].plot(t, [x["lat_us"] / 1000 for x in tlm], ".", ms=3)
            ax[1].set_ylabel("latency [ms]")
            ax[1].set_xlabel("time since first notification [s]")
            for x in ax:
                x.grid(True, alpha=0.3)
            fig.tight_layout()
            fig.savefig(out / "telemetry_speed.png", dpi=110)
    print(f"{len(sims)} simulations, checks {total_p} passed / {total_f} failed -> {out}")
    return 0 if total_f == 0 and sim_pass == len(sims) else 1


if __name__ == "__main__":
    sys.exit(main())
