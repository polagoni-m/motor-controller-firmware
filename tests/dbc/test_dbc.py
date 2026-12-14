"""Check dbc/motor_controller.dbc against the firmware's CAN packing.

The firmware side is the real C code: tests/dbc/canproto_vectors.c is
compiled on the host with lib/motorctl/src/canproto.c. For random and
corner-case values it

* encodes frames in C and decodes them with cantools through the DBC
  (signal values must match the C inputs after the C quantisation), and
  re-encodes them with cantools (bytes must match exactly);
* encodes frames with cantools and decodes them in C.

It also checks frame IDs, DLCs and scalings against canproto.h and the UDS
IDs against app/Kconfig.motor.

    pip install -r tests/dbc/requirements.txt
    python -m pytest tests/dbc -v
"""

from __future__ import annotations

import json
import math
import random
import re
import shutil
import struct
import subprocess
from pathlib import Path

import cantools
import pytest

ROOT = Path(__file__).resolve().parents[2]
DBC = ROOT / "dbc" / "motor_controller.dbc"
HDR = ROOT / "lib" / "motorctl" / "include" / "motorctl" / "canproto.h"
NODE = 1
N_VECTORS = 500

FAULT_BITS = ["FaultOvercurrent", "FaultStall", "FaultUndervoltage", "FaultOvervoltage",
              "FaultCmdTimeout", "FaultSensor"]
SETPOINT_SIGNAL = {1: "SetpointSpeed", 2: "SetpointCurrent", 3: "SetpointDuty"}
SETPOINT_SCALE = {1: 10.0, 2: 1000.0, 3: 10000.0}


def crc8_j1850(data: bytes) -> int:
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def f32(x: float) -> float:
    return struct.unpack("<f", struct.pack("<f", x))[0]


def c_round(x: float) -> int:
    """roundf(): half away from zero."""
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def c_scale(value: float, scale: float) -> int:
    """roundf(value * scale) with the float32 multiply the firmware does."""
    return c_round(f32(f32(value) * f32(scale)))


def sat(v: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, v))


@pytest.fixture(scope="session")
def db():
    return cantools.database.load_file(str(DBC), strict=True)


@pytest.fixture(scope="session")
def vec_exe(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no host C compiler")
    out = tmp_path_factory.mktemp("dbc") / "canproto_vectors"
    subprocess.run([cc, "-std=c11", "-O1", "-Wall", "-Werror",
                    "-I", str(ROOT / "lib" / "motorctl" / "include"),
                    str(Path(__file__).with_name("canproto_vectors.c")),
                    str(ROOT / "lib" / "motorctl" / "src" / "canproto.c"),
                    "-lm", "-o", str(out)], check=True)
    return out


@pytest.fixture(scope="session")
def vectors(vec_exe):
    res = subprocess.run([str(vec_exe), "gen", str(N_VECTORS), "12345"], check=True,
                         capture_output=True, text=True)
    vecs = [json.loads(ln) for ln in res.stdout.splitlines()]
    assert len(vecs) == 3 * N_VECTORS
    return vecs


def header_defines() -> dict[str, float]:
    out = {}
    for name, val in re.findall(r"#define\s+(MC_CAN_\w+)\s+(0x[0-9a-fA-F]+|[0-9.]+)[Uf]?",
                                HDR.read_text()):
        out[name] = float(int(val, 0)) if val.lower().startswith("0x") else float(val)
    return out


# ---------------------------------------------------------------------------
# layout
# ---------------------------------------------------------------------------

def test_ids_dlc_and_scaling_match_the_header(db):
    h = header_defines()
    cmd = db.get_message_by_name("MC_CMD")
    tel = db.get_message_by_name("MC_TELEM")
    hb = db.get_message_by_name("MC_HEARTBEAT")
    assert cmd.frame_id == int(h["MC_CAN_ID_CMD_BASE"]) + NODE
    assert tel.frame_id == int(h["MC_CAN_ID_TELEM_BASE"]) + NODE
    assert hb.frame_id == int(h["MC_CAN_ID_HB_BASE"]) + NODE
    for m in (cmd, tel, hb):
        assert m.length == 8 and not m.is_extended_frame
    assert cmd.get_signal_by_name("SetpointSpeed").scale == pytest.approx(
        1.0 / h["MC_CAN_SPEED_SCALE"])
    assert cmd.get_signal_by_name("SetpointCurrent").scale == pytest.approx(
        1.0 / h["MC_CAN_CURRENT_SCALE"])
    assert cmd.get_signal_by_name("SetpointDuty").scale == pytest.approx(
        1.0 / h["MC_CAN_DUTY_SCALE"])
    assert tel.get_signal_by_name("BusVoltage").scale == pytest.approx(
        1.0 / h["MC_CAN_VM_SCALE"])
    assert db.buses == [] or db.buses[0].baudrate in (None, int(h["MC_CAN_BITRATE"]))
    assert db.dbc.attributes["Baudrate"].value == int(h["MC_CAN_BITRATE"])


def test_uds_ids_match_kconfig(db):
    kconfig = (ROOT / "app" / "Kconfig.motor").read_text()

    def default(sym):
        m = re.search(rf"config {sym}\n(?:.*\n)*?\s+default (0x[0-9a-fA-F]+)", kconfig)
        return int(m.group(1), 16)

    req = db.get_message_by_name("UDS_REQUEST")
    rsp = db.get_message_by_name("UDS_RESPONSE")
    assert req.frame_id == default("MOTOR_UDS_RX_ID") == 0x7E0
    assert rsp.frame_id == default("MOTOR_UDS_TX_ID") == 0x7E8
    assert req.length == rsp.length == 8
    assert req.dbc.attributes["DiagRequest"].value == 1
    assert rsp.dbc.attributes["DiagResponse"].value == 1


def test_no_overlapping_signals(db):
    for msg in db.messages:
        by_mux: dict = {}
        for sig in msg.signals:
            key = tuple(sig.multiplexer_ids or [None])
            bits = set(range(sig.start, sig.start + sig.length))  # all little-endian
            for k in key:
                for other_bits in by_mux.get(k, []):
                    assert not bits & other_bits, (msg.name, sig.name)
            for k in key:
                by_mux.setdefault(k, []).append(bits)
        # multiplexed signals also must not overlap the common signals
        common = [b for k, v in by_mux.items() if k is None for b in v]
        for k, v in by_mux.items():
            if k is None:
                continue
            for b in v:
                assert not any(b & c for c in common), msg.name


# ---------------------------------------------------------------------------
# firmware -> DBC
# ---------------------------------------------------------------------------

def test_firmware_cmd_frames_decode_and_reencode(db, vectors):
    msg = db.get_message_by_name("MC_CMD")
    n = 0
    for v in (x for x in vectors if x["msg"] == "cmd"):
        data = bytes.fromhex(v["data"])
        assert v["id"] == msg.frame_id and v["dlc"] == 8
        sig = db.decode_message(v["id"], data, decode_choices=False)
        mode = v["mode"]
        assert sig["Mode"] == mode
        assert sig["ClearFaults"] == v["flags"] & 1
        assert sig["Counter"] == v["counter"]
        assert sig["Reserved"] == 0
        assert sig["CRC"] == crc8_j1850(data[:7])
        if mode in SETPOINT_SIGNAL:
            raw = sat(c_scale(v["setpoint"], SETPOINT_SCALE[mode]), -32768, 32767)
            assert sig[SETPOINT_SIGNAL[mode]] == pytest.approx(raw / SETPOINT_SCALE[mode])
        else:
            assert data[2:4] == b"\x00\x00"
        again = db.encode_message(v["id"], sig, strict=True)
        assert again == data, (v, again.hex())
        n += 1
    assert n == N_VECTORS


def test_firmware_telem_frames_decode_and_reencode(db, vectors):
    n = 0
    for v in (x for x in vectors if x["msg"] == "telem"):
        data = bytes.fromhex(v["data"])
        sig = db.decode_message(v["id"], data, decode_choices=False)
        assert sig["Speed"] == pytest.approx(
            sat(c_scale(v["speed"], 10.0), -32768, 32767) / 10.0)
        assert sig["Current"] == pytest.approx(
            sat(c_scale(v["current"], 1000.0), -32768, 32767) / 1000.0)
        vm_raw = 0 if v["vm"] <= 0 else min(65535, c_scale(v["vm"], 1000.0))
        assert sig["BusVoltage"] == pytest.approx(vm_raw / 1000.0)
        assert sig["Mode"] == v["mode"]
        faults = sum(int(sig[name]) << i for i, name in enumerate(FAULT_BITS))
        assert faults == v["faults"] and sig["FaultReserved"] == 0
        assert db.encode_message(v["id"], sig, strict=True) == data
        n += 1
    assert n == N_VECTORS


def test_firmware_heartbeat_frames_decode_and_reencode(db, vectors):
    for v in (x for x in vectors if x["msg"] == "hb"):
        data = bytes.fromhex(v["data"])
        sig = db.decode_message(v["id"], data, decode_choices=False)
        assert sig["State"] == v["state"]
        assert sum(int(sig[name]) << i for i, name in enumerate(FAULT_BITS)) == v["faults"]
        assert sig["Uptime"] == v["uptime"]
        assert sig["CmdCount"] == v["cmd_count"]
        assert sig["Counter"] == v["counter"]
        assert db.encode_message(v["id"], sig, strict=True) == data


def test_choices_name_the_modes_and_states(db):
    data = bytes.fromhex("00000000e02e0100")  # TELEM, 12.0 V, mode 1
    assert str(db.decode_message(0x181, data)["Mode"]) == "Speed"
    assert str(db.decode_message(0x701, bytes(8))["State"]) == "Init"


# ---------------------------------------------------------------------------
# DBC -> firmware
# ---------------------------------------------------------------------------

def run_c_decode(vec_exe, frames: list[tuple[int, bytes]]) -> list[dict]:
    text = "".join(f"{fid} {data.hex()}\n" for fid, data in frames)
    res = subprocess.run([str(vec_exe), "decode"], input=text, check=True,
                         capture_output=True, text=True)
    return [json.loads(ln) for ln in res.stdout.splitlines()]


def test_dbc_encoded_frames_decode_in_firmware(db, vec_exe):
    rng = random.Random(7)
    frames, expect = [], []
    limits = {1: 200.0, 2: 1.5, 3: 0.95}
    for i in range(300):
        mode = rng.randrange(5)
        sig = {"Mode": mode, "ClearFaults": rng.randrange(2), "FlagsReserved": 0,
               "Reserved": 0, "Counter": i & 0xFF, "CRC": 0}
        if mode in SETPOINT_SIGNAL:
            q = 1.0 / SETPOINT_SCALE[mode]
            sig[SETPOINT_SIGNAL[mode]] = round(rng.uniform(-limits[mode], limits[mode]) / q) * q
        data = bytearray(db.encode_message(0x201, sig, strict=False))
        data[7] = crc8_j1850(bytes(data[:7]))
        frames.append((0x201, bytes(data)))
        expect.append(("cmd", sig))

        tel = {"Speed": round(rng.uniform(-300, 300), 1),
               "Current": round(rng.uniform(-3, 3), 3),
               "BusVoltage": round(rng.uniform(0, 60), 3), "Mode": rng.randrange(5),
               "FaultReserved": 0}
        for name in FAULT_BITS:
            tel[name] = rng.randrange(2)
        frames.append((0x181, db.encode_message(0x181, tel, strict=True)))
        expect.append(("telem", tel))

    out = run_c_decode(vec_exe, frames)
    assert len(out) == len(frames)
    for (kind, sig), dec in zip(expect, out):
        assert dec["rc"] == 0, (kind, sig, dec)
        if kind == "cmd":
            assert dec["mode"] == sig["Mode"] and dec["counter"] == sig["Counter"]
            assert dec["flags"] == sig["ClearFaults"]
            if sig["Mode"] in SETPOINT_SIGNAL:
                assert dec["setpoint"] == pytest.approx(sig[SETPOINT_SIGNAL[sig["Mode"]]],
                                                        rel=1e-6, abs=1e-6)  # float32
        else:
            assert dec["speed"] == pytest.approx(sig["Speed"], abs=1e-3)  # float32
            assert dec["current"] == pytest.approx(sig["Current"], abs=1e-5)
            assert dec["vm"] == pytest.approx(sig["BusVoltage"], abs=1e-5)
            assert dec["faults"] == sum(sig[n] << i for i, n in enumerate(FAULT_BITS))


def test_firmware_rejects_a_dbc_frame_with_a_bad_crc(db, vec_exe):
    data = bytearray(db.encode_message(0x201, {
        "Mode": 1, "ClearFaults": 0, "FlagsReserved": 0, "SetpointSpeed": 50.0,
        "Reserved": 0, "Counter": 1, "CRC": 0}, strict=True))
    data[7] = crc8_j1850(bytes(data[:7])) ^ 0xFF
    (dec,) = run_c_decode(vec_exe, [(0x201, bytes(data))])
    assert dec["rc"] == -3  # MC_CAN_ERR_CRC
