#!/usr/bin/env python3
"""
NAO V6 11-Leg-Joint Step Response Controller, Dry-Run Validator, and Lossless Exporter.

Supports:
  - sync_config      : Sync Util/Pace/step_experiment_config.yaml -> Config/Scenarios/NaoRL/paceStep.cfg
  - dry_run          : Compile & run C++ PaceStep.h offline tests + full 11-joint dry-run + export + audit
  - status           : Query armed robot PACE_STEP status
  - pause            : Gracefully finish return to q0 and hold in rest
  - recover          : Smoothly return from rest/aborted back to initial stand pose
  - abort            : Immediate safe hold of last generated pose (never drops stiffness suddenly)
  - single_step      : Run 1 joint, 1 amplitude, 1 repeat (e.g., LKneePitch 1 deg pre-check)
  - single_amplitude : Run 1 joint, 1 amplitude, configured repeats (5)
  - single_joint     : Run 1 joint, all configured amplitudes (3 x 5)
  - batch            : Sequentially run all configured joints with per-joint checkpointing & pause/resume
  - resume           : Resume an incomplete batch session directory from the next unfinished joint
  - export           : Losslessly parse a B-Human .log or dry-run JSONL into the outputs/ dataset tree
"""
import argparse
import csv
import datetime as dt
import hashlib
import json
import math
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG_YAML = REPO_ROOT / "Util/Pace/step_experiment_config.yaml"
ROBOT_CFG_PATH = REPO_ROOT / "Config/Scenarios/NaoRL/paceStep.cfg"

# Canonical 11-actuator order matching PaceStep.h / PaceSweep.h.
LEG_JOINTS = (
    "LHipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll",
    "RHipRoll", "RHipPitch", "RKneePitch", "RAnklePitch", "RAnkleRoll",
)

# B-Human enum indices & LoLA wire indices (25-joint NAO V6 LoLA protocol).
BHUMAN_JOINT_ENUM = {
    "LHipYawPitch": 15, "LHipRoll": 16, "LHipPitch": 17, "LKneePitch": 18, "LAnklePitch": 19, "LAnkleRoll": 20,
    "RHipYawPitch": 21, "RHipRoll": 22, "RHipPitch": 23, "RKneePitch": 24, "RAnklePitch": 25, "RAnkleRoll": 26,
}
LOLA_JOINT_INDEX = {
    "LHipYawPitch": 7, "LHipRoll": 8, "LHipPitch": 9, "LKneePitch": 10, "LAnklePitch": 11, "LAnkleRoll": 12,
    "RHipRoll": 13, "RHipPitch": 14, "RKneePitch": 15, "RAnklePitch": 16, "RAnkleRoll": 17,
}

# Default NAO V6 B-Human joint limits (deg) matching Config/Robots/Default/jointLimits.cfg.
JOINT_LIMITS_DEG = {
    "LHipYawPitch": (-65.62, 42.44),
    "LHipRoll": (-21.74, 45.29),
    "LHipPitch": (-93.00, 27.73),
    "LKneePitch": (-5.29, 121.04),
    "LAnklePitch": (-68.15, 52.86),
    "LAnkleRoll": (-22.79, 44.06),
    "RHipRoll": (-45.29, 21.74),
    "RHipPitch": (-93.00, 27.73),
    "RKneePitch": (-5.90, 121.47),
    "RAnklePitch": (-67.97, 53.40),
    "RAnkleRoll": (-44.06, 22.80),
}

PHASE_NAMES = {
    0: "idle",
    1: "initialization",
    2: "baseline",
    3: "positive_step",
    4: "positive_return",
    5: "negative_step",
    6: "negative_return",
    7: "rest",
    8: "recovery",
    9: "finished",
    10: "aborted",
}

STEP_TYPE_NAMES = {0: "hold", 1: "outward", 2: "return"}

FAULT_BITS = {
    1 << 0: "ownership_lost",
    1 << 1: "operator_abort",
    1 << 2: "watchdog_timeout",
    1 << 3: "frame_gap",
    1 << 4: "joint_limit",
    1 << 5: "temperature",
    1 << 6: "current",
    1 << 7: "joint_status",
    1 << 8: "fsr_contact",
    1 << 9: "torso_tilt",
    1 << 10: "gyro",
    1 << 11: "tracking_error",
    1 << 12: "invalid_config",
}

# B-Human Debug protocol helpers (same wire protocol as Util/Pace/left_knee_control.py).
DEBUG_PREFIX = "module:MotionEngine:paceStep"
STATUS_RE = re.compile(
    rb"PACE_STEP\s+(\d+)\s+(\d+)\s+(\d+)\s+([01])\s+(-?\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+([0-9.eE+-]+)\s+([01])\s+(\d+)"
)
MAX_PACKET = 16 * 1024 * 1024


def decode_faults(mask: int) -> list[str]:
    return [name for bit, name in FAULT_BITS.items() if mask & bit]


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def git_info() -> dict:
    try:
        commit = subprocess.check_output(["git", "-C", str(REPO_ROOT), "rev-parse", "HEAD"], text=True).strip()
        dirty = bool(subprocess.check_output(["git", "-C", str(REPO_ROOT), "status", "--porcelain"], text=True).strip())
        return {"commit": commit, "dirty": dirty}
    except Exception:
        return {"commit": None, "dirty": None}


def load_yaml_config(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def write_robot_cfg(cfg: dict, out_path: Path) -> None:
    exp = cfg["experiment"]
    q0 = cfg["initial_pose_rad"]
    saf = cfg["safety"]
    joint_entries = cfg["joints"]
    order = ",".join(j["name"] for j in joint_entries)

    lines = [
        "# Auto-generated from Util/Pace/step_experiment_config.yaml.",
        "# Do not scatter step parameters in C++ source; edit step_experiment_config.yaml and run sync_config.",
        f"leg_stiffness_percent = {int(exp['leg_stiffness_percent'])}",
        f"arm_outward_rad = {float(exp['arm_outward_rad'])}",
        f"arm_transition_seconds = {float(exp['arm_transition_seconds'])}",
        f"leg_transition_seconds = {float(exp['leg_transition_seconds'])}",
        f"baseline_frames = {int(exp['baseline_frames'])}",
        f"hold_frames = {int(exp['hold_frames'])}",
        f"post_hold_frames = {int(exp['post_hold_frames'])}",
        f"repeats_per_amplitude = {int(exp['repeats_per_amplitude'])}",
        "",
        f"joint_order = {order}",
        "",
    ]
    for name in LEG_JOINTS:
        lines.append(f"q0_rad.{name} = {float(q0[name])}")
    lines.append("")
    amps_by_name = {j["name"]: j["amplitudes_deg"] for j in joint_entries}
    for name in LEG_JOINTS:
        amps = ",".join(str(float(a)) for a in amps_by_name[name])
        lines.append(f"amplitudes_deg.{name} = {amps}")
    lines.extend([
        "",
        f"watchdog_timeout_ms = {int(saf['watchdog_timeout_ms'])}",
        f"max_frame_gap_ms = {int(saf['max_frame_gap_ms'])}",
        f"limit_margin_deg = {float(saf['limit_margin_deg'])}",
        f"enable_sensor_checks = {'true' if saf['enable_sensor_checks'] else 'false'}",
        f"max_temperature_c = {int(saf['max_temperature_c'])}",
        f"max_current_ma = {int(saf['max_current_ma'])}",
        f"max_fsr_kg = {float(saf['max_fsr_kg'])}",
        f"max_abs_tilt_deg = {float(saf['max_abs_tilt_deg'])}",
        f"max_rel_tilt_deg = {float(saf['max_rel_tilt_deg'])}",
        f"max_gyro_rad_s = {float(saf['max_gyro_rad_s'])}",
        f"max_tracking_error_deg = {float(saf['max_tracking_error_deg'])}",
        f"tracking_grace_frames = {int(saf['tracking_grace_frames'])}",
        "",
    ])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(lines), encoding="utf-8")


# ---------------- B-Human Debug Client ----------------

def _exact(conn, count):
    data = bytearray()
    while len(data) < count:
        piece = conn.recv(count - len(data))
        if not piece:
            raise ConnectionError("B-Human closed the debug connection")
        data.extend(piece)
    return bytes(data)


def _packet(conn):
    (count,) = struct.unpack("<I", _exact(conn, 4))
    if count > MAX_PACKET:
        raise ValueError("Invalid B-Human Debug packet size")
    return _exact(conn, count) if count else b""


def _messages(queue):
    if len(queue) < 8:
        return
    used, high = struct.unpack_from("<II", queue)
    if used != len(queue) - 8 or (high >> 28):
        raise ValueError("Invalid B-Human Debug queue")
    idx = 8
    while idx + 4 <= len(queue):
        (word,) = struct.unpack_from("<I", queue, idx)
        end = idx + 4 + (word >> 8)
        if end > len(queue):
            raise ValueError("Incomplete B-Human Debug message")
        yield word & 0xFF, queue[idx + 4 : end]
        idx = end


def _send(conn, entries):
    payload = b"".join(struct.pack("<I", (len(d) << 8) | ident) + d for ident, d in entries)
    conn.sendall(struct.pack("<III", len(payload) + 8, len(payload), 0) + payload)


def _text(value: str) -> bytes:
    data = value.encode("ascii")
    return struct.pack("<I", len(data)) + data


def _request(conn, base: int, *commands: str):
    entries = []
    for cmd in commands:
        entries.extend(((base + 16, _text("Motion")), (base + 6, _text(DEBUG_PREFIX + cmd) + b"\x01")))
    _send(conn, entries)


def _handshake(conn) -> int:
    _send(conn, [(0, b"")])
    until = time.monotonic() + 2.0
    while time.monotonic() < until:
        for ident, data in _messages(_packet(conn)):
            if ident == 0 and len(data) == 1:
                return data[0]
        conn.sendall(b"\x00" * 4)
    raise TimeoutError("B-Human Debug did not report message ID offset")


def read_step_status(conn, base: int, *commands: str, send_lock=None) -> dict:
    def do_send():
        _request(conn, base, *commands, "Status")

    if send_lock is None:
        do_send()
    else:
        with send_lock:
            do_send()
    until = time.monotonic() + 2.0
    while time.monotonic() < until:
        for ident, data in _messages(_packet(conn)):
            if ident == base + 15:
                m = STATUS_RE.search(data.replace(b'"', b""))
                if m:
                    g = m.groups()
                    phase = int(g[0])
                    return {
                        "phase": phase,
                        "phase_name": PHASE_NAMES.get(phase, "unknown"),
                        "reason": int(g[1]),
                        "fault_mask": int(g[2]),
                        "faults": decode_faults(int(g[2])),
                        "stand": int(g[3]),
                        "active_joint_index": int(g[4]),
                        "active_joint": LEG_JOINTS[int(g[4])] if 0 <= int(g[4]) < len(LEG_JOINTS) else None,
                        "trial_id": int(g[5]),
                        "step_id": int(g[6]),
                        "repeat_id": int(g[7]),
                        "step_type": STEP_TYPE_NAMES.get(int(g[8]), "unknown"),
                        "amplitude_deg": float(g[9]),
                        "config_loaded": bool(int(g[10])),
                        "leg_stiffness_percent": int(g[11]),
                    }
        if send_lock is None:
            conn.sendall(b"\x00" * 4)
        else:
            with send_lock:
                conn.sendall(b"\x00" * 4)
    raise TimeoutError("Armed MotionEngine PACE_STEP module did not respond")


# ---------------- Lossless Log & JSONL Parsing ----------------

def _bhuman_attr(name: str) -> str:
    return name[0].lower() + name[1:]


def read_frames_from_bhuman_log(log_path: Path, first_frame: int | None = None, last_frame: int | None = None) -> list[dict]:
    sys.path.insert(0, str(REPO_ROOT / "Build/Linux/Python/Develop"))
    from logs import Log  # type: ignore

    rows = []
    log = Log(str(log_path))
    for frame in log:
        if frame.thread != "Motion" or "PaceLoLAExchange" not in frame or "PaceMotionFrame" not in frame:
            continue
        ex = frame["PaceLoLAExchange"]
        pm = frame["PaceMotionFrame"]
        if not getattr(pm, "stepMode", False):
            continue
        seq = int(ex.sensorSequence)
        if first_frame is not None and seq < first_frame:
            continue
        if last_frame is not None and seq > last_frame:
            continue
        if not (pm.ownsRequest and pm.frameTime == ex.motionFrameTime):
            continue

        rec_ns = int(ex.receiveSec) * 1_000_000_000 + int(ex.receiveNsec)
        snd_ns = int(ex.sendBeginSec) * 1_000_000_000 + int(ex.sendBeginNsec)
        snd_end_ns = int(ex.sendEndSec) * 1_000_000_000 + int(ex.sendEndNsec)
        if rec_ns == 0 and ex.receiveUs > 0:
            rec_ns = int(round(ex.receiveUs * 1000.0))
            snd_ns = int(round(ex.sendBeginUs * 1000.0))
            snd_end_ns = int(round(ex.sendEndUs * 1000.0))

        js = frame["JointSensorData"]
        jc = frame["JointCalibration"]
        raw_imu = frame["RawInertialSensorData"]
        inertial = frame["InertialData"]
        fsr = frame["FsrSensorData"]
        sys_s = frame["SystemSensorData"]

        act_idx = int(pm.activeTrialIndex)
        rows.append({
            "frame_id": seq,
            "sensor_frame_id": seq,
            "command_id": int(getattr(ex, "commandSequence", seq)),
            "sensor_receive_time_ns": rec_ns,
            "command_send_time_ns": snd_ns,
            "command_send_end_time_ns": snd_end_ns,
            "trial_id": int(pm.stepTrialId),
            "step_id": int(pm.stepId),
            "active_joint_index": act_idx,
            "active_joint": LEG_JOINTS[act_idx] if 0 <= act_idx < len(LEG_JOINTS) else None,
            "amplitude_deg": float(pm.stepAmplitudeDeg),
            "direction": int(pm.stepDirection),
            "repeat_id": int(pm.stepRepeatId),
            "phase": PHASE_NAMES.get(int(pm.stepPhase), "unknown"),
            "step_type": STEP_TYPE_NAMES.get(int(pm.stepType), "unknown"),
            "hold_frame": int(pm.stepHoldFrame),
            "hold_target": int(pm.stepHoldTarget),
            "reason": int(pm.reason),
            "fault_mask": int(pm.stepFaultMask),
            "q_reference": [float(getattr(pm.stepReference, _bhuman_attr(j))) for j in LEG_JOINTS],
            "q_requested": [float(getattr(pm.generated.angles, _bhuman_attr(j))) for j in LEG_JOINTS],
            "q_target": [float(getattr(ex.rawTarget, _bhuman_attr(j))) if ex.completeSend else math.nan for j in LEG_JOINTS],
            "q_actual": [float(getattr(ex.rawPosition, _bhuman_attr(j))) for j in LEG_JOINTS],
            "stiffness": [float(getattr(ex.normalizedStiffness, _bhuman_attr(j))) if ex.completeSend else math.nan for j in LEG_JOINTS],
            # Signed current in A (JointSensorData.currents is signed short in mA).
            "current": [float(getattr(js.currents, _bhuman_attr(j))) * 0.001 if ex.freshFeedback else math.nan for j in LEG_JOINTS],
            "temperature": [float(getattr(js.temperatures, _bhuman_attr(j))) if ex.freshFeedback else math.nan for j in LEG_JOINTS],
            "status": [int(getattr(js.status, _bhuman_attr(j))) if (ex.jointStatusAvailable and ex.freshFeedback) else None for j in LEG_JOINTS],
            "offsets": [float(getattr(jc.offsets, _bhuman_attr(j))) for j in LEG_JOINTS],
            "gyro": [float(raw_imu.gyro.x), float(raw_imu.gyro.y), float(raw_imu.gyro.z)],
            "acc": [float(raw_imu.acc.x), float(raw_imu.acc.y), float(raw_imu.acc.z)],
            "angle": [float(inertial.angle.x), float(inertial.angle.y)],
            "fsr_left": [float(fsr.pressures.left.fl), float(fsr.pressures.left.fr), float(fsr.pressures.left.bl), float(fsr.pressures.left.br)],
            "fsr_right": [float(fsr.pressures.right.fl), float(fsr.pressures.right.fr), float(fsr.pressures.right.bl), float(fsr.pressures.right.br)],
            "battery_voltage_v": None,  # Not exposed by NAO V6 LoLA / SystemSensorData.
            "battery_level": float(sys_s.batteryLevel),
            "battery_current_a": float(sys_s.batteryCurrent),
            "battery_temperature": float(sys_s.batteryTemperature),
            "battery_charging": bool(sys_s.batteryCharging),
            "cpu_temperature_c": float(sys_s.cpuTemperature),
            "fresh_feedback": bool(ex.freshFeedback),
            "complete_send": bool(ex.completeSend),
            "synthetic_dry_run": False,
        })
    return rows


def read_frames_from_jsonl(jsonl_path: Path) -> list[dict]:
    rows = []
    with jsonl_path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            r = json.loads(line)
            r.setdefault("battery_voltage_v", None)
            rows.append(r)
    return rows


# ---------------- Integrity Analysis & Dataset Export (Section 12 & 13) ----------------

def _direction_label(direction_int: int) -> str:
    if direction_int > 0:
        return "positive"
    if direction_int < 0:
        return "negative"
    return "none"


def build_step_events(rows: list[dict], expected_hold_frames: int) -> tuple[list[dict], dict[int, int]]:
    """
    Identify every step transition from logged frames.
    Time zero of each step = command_send_time_ns of the FIRST frame where the new target is actually sent.
    Also validates single-frame switching, direct +A <-> -A jump absence, and inactive-joint constancy.
    """
    events = []
    step_start_ns_map: dict[int, int] = {}

    active_phases = {"positive_step", "positive_return", "negative_step", "negative_return"}
    idx = 0
    n = len(rows)
    while idx < n:
        r = rows[idx]
        if r["phase"] not in active_phases or r["step_id"] <= 0:
            idx += 1
            continue
        sid = r["step_id"]
        start_i = idx
        while idx < n and rows[idx]["step_id"] == sid and rows[idx]["phase"] == r["phase"]:
            idx += 1
        end_i = idx - 1
        seg = rows[start_i : end_i + 1]
        j_idx = r["active_joint_index"]
        j_name = LEG_JOINTS[j_idx] if 0 <= j_idx < len(LEG_JOINTS) else "unknown"
        q_before = rows[start_i - 1]["q_target"][j_idx] if start_i > 0 else r["q_reference"][j_idx]
        q_after = seg[0]["q_target"][j_idx]
        delta_q = q_after - q_before
        q0 = seg[0]["q_reference"][j_idx]
        cmd_ns = seg[0]["command_send_time_ns"]
        step_start_ns_map[sid] = cmd_ns

        # Integrity checks for this step (NO dynamics / error metrics!).
        invalid_reasons = []
        hold_frames = len(seg)
        if hold_frames != expected_hold_frames:
            invalid_reasons.append(f"hold_frames={hold_frames}!=expected_{expected_hold_frames}")

        # Single-frame switch & constant target throughout the hold.
        targets_in_seg = [row["q_target"][j_idx] for row in seg]
        if not all(math.isfinite(v) for v in targets_in_seg):
            invalid_reasons.append("non_finite_target")
        elif max(abs(v - q_after) for v in targets_in_seg) > 1e-6:
            invalid_reasons.append("target_not_constant_during_hold")

        # Forbid direct +A <-> -A jump: either q_before==q0 (outward) or q_after==q0 (return).
        if r["step_type"] == "outward" and abs(q_before - q0) > 1e-5:
            invalid_reasons.append("outward_not_starting_from_q0")
        if r["step_type"] == "return" and abs(q_after - q0) > 1e-5:
            invalid_reasons.append("return_not_ending_at_q0")

        # Inactive joints must remain strictly at q_reference.
        for row in seg:
            for k in range(len(LEG_JOINTS)):
                if k != j_idx and abs(row["q_target"][k] - row["q_reference"][k]) > 1e-5:
                    invalid_reasons.append(f"inactive_joint_moved:{LEG_JOINTS[k]}")
                    break
            if any(x.startswith("inactive_joint_moved") for x in invalid_reasons):
                break

        if any((not row["fresh_feedback"]) or (not row["complete_send"]) for row in seg):
            invalid_reasons.append("bad_exchange_frame")

        events.append({
            "step_id": sid,
            "joint_name": j_name,
            "repeat_id": r["repeat_id"],
            "step_type": r["step_type"],
            "direction": _direction_label(r["direction"]),
            "amplitude_deg": r["amplitude_deg"],
            "phase": r["phase"],
            "q_before_rad": q_before,
            "q_after_rad": q_after,
            "delta_q_rad": delta_q,
            "command_send_time_ns": cmd_ns,
            "start_frame": seg[0]["frame_id"],
            "end_frame": seg[-1]["frame_id"],
            "actual_hold_frames": hold_frames,
            "valid": len(invalid_reasons) == 0,
            "invalid_reason": ";".join(invalid_reasons),
        })

    return events, step_start_ns_map


def compute_integrity_report(rows: list[dict], events: list[dict], expected_hold_frames: int) -> dict:
    """Strictly Section 12 data integrity checks (NO RMSE/velocity/acc/delay/dynamics)."""
    if not rows:
        return {"error": "empty_dataset"}

    rec_ns = np.array([r["sensor_receive_time_ns"] for r in rows], dtype=np.int64)
    snd_ns = np.array([r["command_send_time_ns"] for r in rows], dtype=np.int64)
    snd_end_ns = np.array([r["command_send_end_time_ns"] for r in rows], dtype=np.int64)
    fids = np.array([r["frame_id"] for r in rows], dtype=np.int64)

    rec_dt_ms = np.diff(rec_ns) / 1e6
    snd_dt_ms = np.diff(snd_ns) / 1e6
    fid_diff = np.diff(fids)

    def interval_buckets(dt_ms):
        return {
            "lt_10p5_ms": int(np.sum(dt_ms < 10.5)),
            "around_11_ms": int(np.sum((dt_ms >= 10.5) & (dt_ms < 11.5))),
            "around_12_ms": int(np.sum((dt_ms >= 11.5) & (dt_ms < 12.5))),
            "around_13_ms": int(np.sum((dt_ms >= 12.5) & (dt_ms < 13.5))),
            "ge_13p5_ms": int(np.sum(dt_ms >= 13.5)),
        }

    # NaN / invalid sensor value counts.
    nan_counts = {"q_actual": 0, "q_target": 0, "stiffness": 0, "current": 0, "temperature": 0, "imu": 0, "fsr": 0}
    missing_status = 0
    for r in rows:
        for k in ("q_actual", "q_target", "stiffness", "current", "temperature"):
            nan_counts[k] += sum(1 for v in r[k] if v is None or not math.isfinite(float(v)))
        missing_status += sum(1 for v in r["status"] if v is None)
        nan_counts["imu"] += sum(1 for v in (*r["gyro"], *r["acc"], *r["angle"]) if v is None or not math.isfinite(float(v)))
        nan_counts["fsr"] += sum(1 for v in (*r["fsr_left"], *r["fsr_right"]) if v is None or not math.isfinite(float(v)))

    # Causality traceability: receive_ns <= send_begin_ns <= send_end_ns < next_receive_ns
    causal_ok_same_frame = int(np.sum((rec_ns <= snd_ns) & (snd_ns <= snd_end_ns)))
    causal_ok_next_frame = int(np.sum(snd_end_ns[:-1] < rec_ns[1:])) if len(rows) > 1 else 0

    pos_out = sum(1 for e in events if e["step_type"] == "outward" and e["direction"] == "positive")
    neg_out = sum(1 for e in events if e["step_type"] == "outward" and e["direction"] == "negative")
    ret_cnt = sum(1 for e in events if e["step_type"] == "return")
    hold_list = [e["actual_hold_frames"] for e in events]
    invalid_events = [e for e in events if not e["valid"]]

    return {
        "total_frames": len(rows),
        "effective_duration_s": float((rec_ns[-1] - rec_ns[0]) / 1e9),
        "sensor_period_ms": {
            "mean": float(np.mean(rec_dt_ms)) if len(rec_dt_ms) else None,
            "median": float(np.median(rec_dt_ms)) if len(rec_dt_ms) else None,
            "std": float(np.std(rec_dt_ms)) if len(rec_dt_ms) else None,
            "min": float(np.min(rec_dt_ms)) if len(rec_dt_ms) else None,
            "max": float(np.max(rec_dt_ms)) if len(rec_dt_ms) else None,
            "distribution": interval_buckets(rec_dt_ms) if len(rec_dt_ms) else {},
        },
        "command_period_ms": {
            "mean": float(np.mean(snd_dt_ms)) if len(snd_dt_ms) else None,
            "median": float(np.median(snd_dt_ms)) if len(snd_dt_ms) else None,
            "std": float(np.std(snd_dt_ms)) if len(snd_dt_ms) else None,
            "min": float(np.min(snd_dt_ms)) if len(snd_dt_ms) else None,
            "max": float(np.max(snd_dt_ms)) if len(snd_dt_ms) else None,
            "distribution": interval_buckets(snd_dt_ms) if len(snd_dt_ms) else {},
        },
        "duplicate_frame_ids": int(np.sum(fid_diff == 0)) if len(fid_diff) else 0,
        "missing_sequence_frames": int(np.maximum(fid_diff - 1, 0).sum()) if len(fid_diff) else 0,
        "reversed_sensor_timestamps": int(np.sum(rec_dt_ms <= 0)) if len(rec_dt_ms) else 0,
        "reversed_command_timestamps": int(np.sum(snd_dt_ms <= 0)) if len(snd_dt_ms) else 0,
        "stale_feedback_frames": sum(1 for r in rows if not r["fresh_feedback"]),
        "incomplete_send_frames": sum(1 for r in rows if not r["complete_send"]),
        "nan_or_invalid_values": nan_counts,
        "missing_joint_status_entries": missing_status,
        "unavailable_fields": {
            "battery_voltage_v": "Not exposed by NAO V6 LoLA / SystemSensorData interface (left null, never zero-filled)."
        },
        "step_counts": {
            "total_target_transitions": len(events),
            "outward_total": pos_out + neg_out,
            "outward_positive": pos_out,
            "outward_negative": neg_out,
            "return_total": ret_cnt,
            "valid_steps": len(events) - len(invalid_events),
            "invalid_steps": len(invalid_events),
        },
        "hold_frames_summary": {
            "expected": expected_hold_frames,
            "min": min(hold_list) if hold_list else 0,
            "max": max(hold_list) if hold_list else 0,
            "exact_match_count": sum(1 for h in hold_list if h == expected_hold_frames),
        },
        "timestamp_causality": {
            "same_frame_receive_le_send_begin_le_send_end": f"{causal_ok_same_frame}/{len(rows)}",
            "send_end_lt_next_receive": f"{causal_ok_next_frame}/{max(len(rows) - 1, 0)}",
        },
        "single_frame_switch_all_valid": all("target_not_constant_during_hold" not in e["invalid_reason"] for e in events),
        "no_direct_pos_neg_jump_all_valid": all(
            ("outward_not_starting_from_q0" not in e["invalid_reason"]) and ("return_not_ending_at_q0" not in e["invalid_reason"])
            for e in events
        ),
        "inactive_joints_constant_all_valid": all("inactive_joint_moved" not in e["invalid_reason"] for e in events),
    }


def _csv_headers() -> list[str]:
    hdr = [
        "frame_id", "sensor_frame_id", "command_id",
        "sensor_receive_time_ns", "command_send_time_ns", "command_send_end_time_ns", "relative_time_s",
        "experiment_id", "trial_id", "step_id", "active_joint", "amplitude_deg", "direction", "repeat_id",
        "phase", "step_type", "step_start_time_ns", "time_since_step_s",
        "reason", "fault_mask", "fresh_feedback", "complete_send",
    ]
    for j in LEG_JOINTS:
        hdr.extend([
            f"q_reference_{j}", f"q_requested_{j}", f"q_target_{j}", f"q_actual_{j}",
            f"stiffness_{j}", f"current_{j}", f"temperature_{j}", f"status_{j}", f"offset_{j}",
        ])
    hdr.extend([
        "gyro_x", "gyro_y", "gyro_z",
        "acc_x", "acc_y", "acc_z",
        "angle_x", "angle_y",
        "fsr_left_fl", "fsr_left_fr", "fsr_left_rl", "fsr_left_rr",
        "fsr_right_fl", "fsr_right_fr", "fsr_right_rl", "fsr_right_rr",
        "battery_voltage_v", "battery_level", "battery_current_a",
        "battery_temperature", "battery_charging", "cpu_temperature_c",
    ])
    return hdr


def _format_frame_row(r: dict, exp_id: str, t0_ns: int, step_start_ns_map: dict[int, int]) -> list:
    sid = r["step_id"]
    step_start_ns = step_start_ns_map.get(sid, "") if sid > 0 else ""
    time_since_step = (r["sensor_receive_time_ns"] - step_start_ns) / 1e9 if isinstance(step_start_ns, int) else ""
    rel_s = (r["sensor_receive_time_ns"] - t0_ns) / 1e9
    out = [
        r["frame_id"], r["sensor_frame_id"], r["command_id"],
        r["sensor_receive_time_ns"], r["command_send_time_ns"], r["command_send_end_time_ns"], f"{rel_s:.9f}",
        exp_id, r["trial_id"], sid, r["active_joint"] or "", r["amplitude_deg"], _direction_label(r["direction"]),
        r["repeat_id"], r["phase"], r["step_type"], step_start_ns,
        f"{time_since_step:.9f}" if isinstance(time_since_step, float) else "",
        r["reason"], r["fault_mask"], int(bool(r["fresh_feedback"])), int(bool(r["complete_send"])),
    ]
    for i in range(len(LEG_JOINTS)):
        out.extend([
            r["q_reference"][i], r["q_requested"][i], r["q_target"][i], r["q_actual"][i],
            r["stiffness"][i], r["current"][i], r["temperature"][i],
            "" if r["status"][i] is None else r["status"][i], r["offsets"][i],
        ])
    out.extend([
        *r["gyro"], *r["acc"], *r["angle"],
        *r["fsr_left"], *r["fsr_right"],
        "" if r.get("battery_voltage_v") is None else r["battery_voltage_v"],
        r["battery_level"], r["battery_current_a"], r["battery_temperature"],
        int(bool(r["battery_charging"])), r["cpu_temperature_c"],
    ])
    return out


def export_dataset(
    rows: list[dict],
    cfg: dict,
    cfg_yaml_path: Path,
    out_dir: Path,
    experiment_id: str,
    mode: str,
    source_log_paths: list[Path] | None = None,
    synthetic_dry_run: bool = False,
) -> dict:
    """Write the complete Section 13 directory tree, integrity report, SHA-256 manifest, and README."""
    out_dir.mkdir(parents=True, exist_ok=False)
    for sub in ("raw", "config", "metadata", "quality"):
        (out_dir / sub).mkdir()
    for j in LEG_JOINTS:
        (out_dir / "raw" / j).mkdir()

    expected_hold = int(cfg["experiment"]["hold_frames"])
    events, step_start_map = build_step_events(rows, expected_hold)
    integrity = compute_integrity_report(rows, events, expected_hold)
    t0_ns = rows[0]["sensor_receive_time_ns"] if rows else 0

    # 1. Config files
    shutil.copy2(cfg_yaml_path, out_dir / "config/experiment_config.yaml")
    (out_dir / "config/initial_pose.json").write_text(json.dumps({
        "coordinate_frame": "B-Human joint-request radians (fixed reference q0, never re-centered from encoders)",
        "leg_joints_rad": cfg["initial_pose_rad"],
        "arm_outward_rad": {
            "LShoulderRoll": float(cfg["experiment"]["arm_outward_rad"]),
            "RShoulderRoll": -float(cfg["experiment"]["arm_outward_rad"]),
        },
    }, indent=2), encoding="utf-8")
    (out_dir / "config/stiffness.json").write_text(json.dumps({
        "leg_stiffness_percent": int(cfg["experiment"]["leg_stiffness_percent"]),
        "leg_stiffness_lola_normalized": float(cfg["experiment"]["leg_stiffness_percent"]) * 0.01,
        "non_leg_default_stiffness_percent": cfg.get("non_leg_default_stiffness_percent", {}),
    }, indent=2), encoding="utf-8")
    (out_dir / "config/joint_limits.json").write_text(json.dumps({
        "unit": "deg",
        "source": "Config/Robots/Default/jointLimits.cfg",
        "safety_margin_deg": float(cfg["safety"]["limit_margin_deg"]),
        "limits_deg": {k: {"min": v[0], "max": v[1]} for k, v in JOINT_LIMITS_DEG.items()},
    }, indent=2), encoding="utf-8")
    (out_dir / "config/joint_mapping.json").write_text(json.dumps({
        "independent_leg_actuators": list(LEG_JOINTS),
        "bhuman_joint_enum_index": BHUMAN_JOINT_ENUM,
        "lola_wire_index_25": LOLA_JOINT_INDEX,
        "hip_yaw_pitch_coupling": "NAO V6 shares one physical motor (LoLA index 7 = LHipYawPitch). MotionEngine mirrors RHipYawPitch = LHipYawPitch; NaoProvider only transmits LHipYawPitch.",
    }, indent=2), encoding="utf-8")

    # 2. Raw per-joint continuous CSVs + full session continuous CSV
    hdr = _csv_headers()
    with (out_dir / "raw/session_all_frames.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(hdr)
        for r in rows:
            w.writerow(_format_frame_row(r, experiment_id, t0_ns, step_start_map))

    # Group continuous segments by active_joint (preserving full baseline + steps + return for each joint).
    per_joint_rows: dict[str, list[dict]] = {j: [] for j in LEG_JOINTS}
    for r in rows:
        aj = r.get("active_joint")
        if aj in per_joint_rows:
            per_joint_rows[aj].append(r)

    completed_joints = []
    for j in LEG_JOINTS:
        j_rows = per_joint_rows[j]
        if not j_rows:
            continue
        completed_joints.append(j)
        with (out_dir / "raw" / j / "frames.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(hdr)
            for r in j_rows:
                w.writerow(_format_frame_row(r, experiment_id, t0_ns, step_start_map))

    if source_log_paths:
        src_dir = out_dir / "raw/_source_logs"
        src_dir.mkdir(exist_ok=True)
        for p in source_log_paths:
            if p.exists():
                shutil.copy2(p, src_dir / p.name)

    # 3. Metadata: step_events.csv, session.json, schema.json
    ev_cols = [
        "step_id", "joint_name", "repeat_id", "step_type", "direction",
        "q_before_rad", "q_after_rad", "delta_q_rad", "command_send_time_ns",
        "start_frame", "end_frame", "actual_hold_frames", "valid", "invalid_reason",
    ]
    with (out_dir / "metadata/step_events.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=ev_cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(events)

    session_meta = {
        "experiment_id": experiment_id,
        "mode": mode,
        "synthetic_dry_run": synthetic_dry_run,
        "created_utc": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "robot_name": cfg["experiment"]["robot_name"],
        "robot_ip": cfg["experiment"]["robot_ip"],
        "scenario": cfg["experiment"]["scenario"],
        "git": git_info(),
        "completed_joints": completed_joints,
        "configured_joint_order": [j["name"] for j in cfg["joints"]],
        "total_frames": len(rows),
        "total_step_events": len(events),
        "clock_source": "CLOCK_MONOTONIC (robot local monotonic clock; synthetic deterministic jitter in dry_run)",
        "notes": "SYNTHETIC DRY-RUN ONLY (NOT REAL ROBOT DATA)." if synthetic_dry_run else "Physical NAO V6 LoLA recording.",
    }
    (out_dir / "metadata/session.json").write_text(json.dumps(session_meta, indent=2), encoding="utf-8")

    schema = {
        "frame_csv_columns": hdr,
        "step_events_columns": ev_cols,
        "units": {
            "angles": "rad (config amplitudes in deg converted to rad)",
            "timestamps": "ns (integer CLOCK_MONOTONIC) and s (relative float)",
            "current": "A (signed, converted from JointSensorData.currents signed mA * 0.001; raw sign preserved)",
            "temperature": "degC",
            "gyro": "rad/s (RawInertialSensorData)",
            "acc": "m/s^2 (RawInertialSensorData, B-Human sign convention)",
            "torso_angle": "rad (InertialData.angle x=roll, y=pitch)",
            "fsr": "kg (4 sensors per foot: fl, fr, rl, rr)",
            "stiffness": "normalized [0.0, 1.0] sent to LoLA",
        },
        "missing_or_unavailable_fields": {
            "battery_voltage_v": "Not provided by NAO V6 LoLA / SystemSensorData; stored as empty/null, never 0.",
        },
        "causality": "In B-Human Motion loop, recv() happens in afterFrame() BEFORE the next frame runs MotionEngine and send(). Therefore on row k, sensor_receive_time_ns < command_send_time_ns <= command_send_end_time_ns, and q_actual on row k was received BEFORE q_target on row k was transmitted. Angles are NEVER shifted and no delay is subtracted.",
        "step_time_zero": "step_start_time_ns is defined strictly as command_send_time_ns of the first LoLA packet transmitting the new target angle. time_since_step_s = (sensor_receive_time_ns - step_start_time_ns) / 1e9.",
        "q_requested_vs_q_target": "q_requested is PaceStep's requested target in B-Human coordinates before JointLimits::clamp and JointCalibration.offsets; q_target is the final wire float transmitted to LoLA after clamp, broken-joint handling, and +JointCalibration.offsets.",
    }
    (out_dir / "metadata/schema.json").write_text(json.dumps(schema, indent=2), encoding="utf-8")

    # 4. Quality: frame_quality.csv + collection_report.md (STRICTLY integrity metrics only!)
    fq_cols = ["joint_name", "frames", "outward_positive", "outward_negative", "return_steps",
               "valid_steps", "invalid_steps", "min_hold_frames", "max_hold_frames"]
    fq_rows = []
    for j in [e["name"] for e in cfg["joints"]]:
        je = [e for e in events if e["joint_name"] == j]
        holds = [e["actual_hold_frames"] for e in je]
        fq_rows.append({
            "joint_name": j,
            "frames": len(per_joint_rows[j]),
            "outward_positive": sum(1 for e in je if e["step_type"] == "outward" and e["direction"] == "positive"),
            "outward_negative": sum(1 for e in je if e["step_type"] == "outward" and e["direction"] == "negative"),
            "return_steps": sum(1 for e in je if e["step_type"] == "return"),
            "valid_steps": sum(1 for e in je if e["valid"]),
            "invalid_steps": sum(1 for e in je if not e["valid"]),
            "min_hold_frames": min(holds) if holds else 0,
            "max_hold_frames": max(holds) if holds else 0,
        })
    with (out_dir / "quality/frame_quality.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fq_cols)
        w.writeheader()
        w.writerows(fq_rows)

    sp = integrity["sensor_period_ms"]
    cp = integrity["command_period_ms"]
    sc = integrity["step_counts"]
    hf = integrity["hold_frames_summary"]
    report_md = f"""# Step Response Data Collection Integrity Report

- **Experiment ID**: `{experiment_id}`
- **Mode**: `{mode}` ({'SYNTHETIC DRY-RUN' if synthetic_dry_run else 'PHYSICAL NAO V6'})
- **Total Frames**: `{integrity['total_frames']}`
- **Effective Duration**: `{integrity['effective_duration_s']:.3f} s`

## 1. Timing & Sampling Period Integrity
- **Sensor Receive Period (ms)**: mean=`{sp['mean']:.4f}`, median=`{sp['median']:.4f}`, std=`{sp['std']:.4f}`, min=`{sp['min']:.4f}`, max=`{sp['max']:.4f}`
  - Distribution: `<10.5ms={sp['distribution'].get('lt_10p5_ms',0)}`, `11ms={sp['distribution'].get('around_11_ms',0)}`, `12ms={sp['distribution'].get('around_12_ms',0)}`, `13ms={sp['distribution'].get('around_13_ms',0)}`, `>=13.5ms={sp['distribution'].get('ge_13p5_ms',0)}`
- **Command Send Period (ms)**: mean=`{cp['mean']:.4f}`, median=`{cp['median']:.4f}`, std=`{cp['std']:.4f}`, min=`{cp['min']:.4f}`, max=`{cp['max']:.4f}`
- **Duplicate frame IDs**: `{integrity['duplicate_frame_ids']}`
- **Missing sequence frames**: `{integrity['missing_sequence_frames']}`
- **Reversed timestamps (sensor / command)**: `{integrity['reversed_sensor_timestamps']}` / `{integrity['reversed_command_timestamps']}`
- **Causality traceability**:
  - `receive_ns <= send_begin_ns <= send_end_ns`: `{integrity['timestamp_causality']['same_frame_receive_le_send_begin_le_send_end']}`
  - `send_end_ns < next_receive_ns`: `{integrity['timestamp_causality']['send_end_lt_next_receive']}`

## 2. Step Transition & Hold Integrity
- **Total target transitions**: `{sc['total_target_transitions']}`
- **Outward steps**: `{sc['outward_total']}` (positive=`{sc['outward_positive']}`, negative=`{sc['outward_negative']}`)
- **Return steps**: `{sc['return_total']}`
- **Valid / Invalid steps**: `{sc['valid_steps']}` / `{sc['invalid_steps']}`
- **Hold frames per step**: expected=`{hf['expected']}`, min=`{hf['min']}`, max=`{hf['max']}`, exact_match=`{hf['exact_match_count']}/{sc['total_target_transitions']}`
- **Single-frame switching valid**: `{integrity['single_frame_switch_all_valid']}`
- **No direct +A <-> -A jump**: `{integrity['no_direct_pos_neg_jump_all_valid']}`
- **Inactive joints constant at q0**: `{integrity['inactive_joints_constant_all_valid']}`

## 3. Sensor Completeness
- **Stale feedback frames**: `{integrity['stale_feedback_frames']}`
- **Incomplete send frames**: `{integrity['incomplete_send_frames']}`
- **NaN / invalid value counts**: `{json.dumps(integrity['nan_or_invalid_values'])}`
- **Missing joint status entries**: `{integrity['missing_joint_status_entries']}`
- **Unavailable fields**: `battery_voltage_v` — {integrity['unavailable_fields']['battery_voltage_v']}
"""
    (out_dir / "quality/collection_report.md").write_text(report_md, encoding="utf-8")

    # 5. Dataset README.md (all 9 required documentation points from Section 13)
    readme_md = f"""# NAO V6 Step Response Dataset (`{experiment_id}`)

> {'**NOTICE: This directory is a synthetic offline dry-run verification output, NOT physical robot data.**' if synthetic_dry_run else 'Physical NAO V6 suspended bench step-response dataset for Sim-to-Real validation in `nao_rl`.'}

## 1. Directory Structure
- `raw/<JointName>/frames.csv`: Continuous raw frame log for each tested leg actuator (all 11 leg joints + IMU + 8 FSRs + system data on every row).
- `raw/session_all_frames.csv`: Continuous session-wide frame log including initialization, baseline, steps, rest, and recovery.
- `config/`: Snapshot of `experiment_config.yaml`, `initial_pose.json`, `stiffness.json`, `joint_limits.json`, `joint_mapping.json`.
- `metadata/`: `session.json`, `step_events.csv`, `schema.json`, and `manifest.json` (SHA-256 checksums + Git commit).
- `quality/`: `frame_quality.csv` and `collection_report.md` (collection integrity checks only; no dynamics analysis).

## 2. Field Definitions & Units
- Angles (`q_reference_*`, `q_requested_*`, `q_target_*`, `q_actual_*`, `offset_*`, `angle_x/y`): **rad** (B-Human joint axes; `q_target` and `q_actual` are raw LoLA wire coordinates where `q_target = clamp(q_requested) + offset`).
- Timestamps (`sensor_receive_time_ns`, `command_send_time_ns`, `command_send_end_time_ns`, `step_start_time_ns`): **integer ns** from robot local `CLOCK_MONOTONIC` (`clock_gettime`). Relative times (`relative_time_s`, `time_since_step_s`): **s**.
- Currents (`current_*`): **signed A** (`JointSensorData.currents` signed mA × 0.001, raw sign preserved).
- Temperatures (`temperature_*`, `cpu_temperature_c`): **°C**.
- IMU (`gyro_*` in **rad/s**, `acc_*` in **m/s²** with B-Human inverted acc sign convention).
- FSRs (`fsr_left_*`, `fsr_right_*`): **kg** (4 sensors per foot: `fl, fr, rl, rr`).
- Battery: `battery_level` `[0,1]`, `battery_current_a` (A), `battery_temperature`, `battery_charging`. `battery_voltage_v` is left empty/null because NAO V6 LoLA / `SystemSensorData` does not expose battery voltage.

## 3. Timestamp Causality & Command/Feedback Correspondence
In B-Human's 12 ms `Motion` loop (`Src/Threads/Motion.cpp` + `NaoProvider.cpp`), LoLA `recv()` runs at the end of the previous cycle (`afterFrame`), then `MotionEngine` computes targets, then `send()` runs in `afterModules`. Therefore on every frame row `k`:
`sensor_receive_time_ns < command_send_time_ns <= command_send_end_time_ns < next_sensor_receive_time_ns`.
`q_actual` on row `k` was received **before** `q_target` on row `k` was sent. No angle shifting and no delay subtraction are performed. `step_start_time_ns` is strictly `command_send_time_ns` of the first frame sending the new step target.

## 4. Joint Ordering & HipYawPitch Coupling
Canonical 11 independent leg actuators: `{', '.join(LEG_JOINTS)}`.
`LHipYawPitch` and `RHipYawPitch` share a single physical motor on NAO V6 (LoLA index 7). `MotionEngine` always mirrors `RHipYawPitch = LHipYawPitch` internally, and `NaoProvider` transmits only the single physical `LHipYawPitch` slot.

## 5. Acquisition Conditions & Anomaly Handling
- Fixed reference posture `q0` and leg stiffness (`{cfg['experiment']['leg_stiffness_percent']}%` = `{cfg['experiment']['leg_stiffness_percent']*0.01:.2f}`) match the Chirp identification setup.
- All frames including any abnormal/aborted segments are preserved without deletion, smoothing, or resampling; abnormal states are flagged via `phase`, `reason`, `fault_mask`, `fresh_feedback`, `complete_send`, and `step_events.csv:valid/invalid_reason`.
"""
    (out_dir / "README.md").write_text(readme_md, encoding="utf-8")

    # 6. Manifest with SHA-256 of every generated file
    files_manifest = {}
    for p in sorted(out_dir.rglob("*")):
        if p.is_file() and p.name != "manifest.json":
            rel = str(p.relative_to(out_dir))
            files_manifest[rel] = {"bytes": p.stat().st_size, "sha256": sha256_file(p)}
    manifest = {
        "experiment_id": experiment_id,
        "git": git_info(),
        "files": files_manifest,
    }
    (out_dir / "metadata/manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return integrity


# ---------------- Commands ----------------

def cmd_sync_config(args):
    cfg = load_yaml_config(args.config)
    write_robot_cfg(cfg, args.robot_cfg)
    print(f"Synced {args.config} -> {args.robot_cfg}")


def cmd_dry_run(args):
    cfg = load_yaml_config(args.config)
    write_robot_cfg(cfg, ROBOT_CFG_PATH)

    build_dir = Path("/tmp/pace_step_offline_build")
    build_dir.mkdir(parents=True, exist_ok=True)
    test_bin = build_dir / "step_offline_test"
    jsonl_path = build_dir / "dry_run_frames.jsonl"

    compile_cmd = [
        "c++", "-std=c++20", "-O2", "-Wall", "-Wextra",
        "-I", str(REPO_ROOT / "Src"),
        str(REPO_ROOT / "Util/Pace/step_offline_test.cpp"),
        "-o", str(test_bin),
    ]
    print("Compiling C++ offline test harness...")
    subprocess.run(compile_cmd, check=True)

    print("Running C++ safety fault-injection tests & full 11-joint dry-run...")
    subprocess.run([str(test_bin), "--config", str(ROBOT_CFG_PATH), "--dry-run-jsonl", str(jsonl_path)], check=True)

    rows = read_frames_from_jsonl(jsonl_path)
    ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = args.output_dir or (REPO_ROOT / "outputs" / f"nao_step_dryrun_{ts}")
    exp_id = out_dir.name
    integrity = export_dataset(rows, cfg, args.config, out_dir, exp_id, mode="dry_run", synthetic_dry_run=True)

    # Extra offline test: simulate mid-batch interrupt after 3 joints -> save -> resume remaining 8 joints!
    part1_joints = [j["name"] for j in cfg["joints"][:3]]
    part1_rows = [r for r in rows if r.get("active_joint") in part1_joints]
    part1_dir = build_dir / f"interrupt_test_{ts}"
    if part1_dir.exists():
        shutil.rmtree(part1_dir)
    export_dataset(part1_rows, cfg, args.config, part1_dir, "interrupt_test", mode="batch_interrupted", synthetic_dry_run=True)
    sess = json.loads((part1_dir / "metadata/session.json").read_text(encoding="utf-8"))
    remaining = [j["name"] for j in cfg["joints"] if j["name"] not in set(sess["completed_joints"])]
    assert sess["completed_joints"] == part1_joints, f"Expected {part1_joints}, got {sess['completed_joints']}"
    assert len(remaining) == 8, f"Expected 8 remaining joints after 3-joint interrupt, got {len(remaining)}"
    print(f"[PASS] Interrupt/resume persistence verified: saved={len(sess['completed_joints'])} joints, remaining={len(remaining)} joints.")

    # Verify independent CSV/JSON parsing of exported files.
    with (out_dir / "metadata/step_events.csv").open("r", encoding="utf-8") as f:
        parsed_events = list(csv.DictReader(f))
    assert len(parsed_events) == 660, f"Expected 660 step events, got {len(parsed_events)}"
    assert all(e["valid"] == "True" for e in parsed_events), "Found invalid step events in dry-run!"
    assert integrity["step_counts"]["outward_total"] == 330
    assert integrity["step_counts"]["return_total"] == 330
    assert integrity["single_frame_switch_all_valid"]
    assert integrity["no_direct_pos_neg_jump_all_valid"]
    assert integrity["inactive_joints_constant_all_valid"]
    print(f"[PASS] Independent export & integrity audit passed -> {out_dir}")
    print(json.dumps(integrity, indent=2))


def _run_trial_on_conn(conn, base: int, send_lock, joint_idx: int, amp_idx: int, repeats_one: bool, auto_recover: bool, timeout_s: float) -> dict:
    st = read_step_status(conn, base, send_lock=send_lock)
    print(f"Pre-trial status: {json.dumps(st)}", flush=True)
    if st["stand"] != 1 or st["phase_name"] not in ("idle", "rest", "finished"):
        raise RuntimeError(f"Robot not ready for step trial: {st}")
    prev_trial_id = st["trial_id"]

    setup_cmds = [
        f"SelectJoint{joint_idx}",
        "SelectAmpAll" if amp_idx < 0 else f"SelectAmp{amp_idx}",
        "Repeats1" if repeats_one else "RepeatsConfig",
        "AutoRecoverOn" if auto_recover else "AutoRecoverOff",
        "KeepAlive",
        "Start",
    ]
    with send_lock:
        _request(conn, base, *setup_cmds)

    deadline = time.monotonic() + timeout_s
    last_phase = None
    target_done = "finished" if auto_recover else "rest"
    seen_new_trial = False
    while time.monotonic() < deadline:
        cur = read_step_status(conn, base, send_lock=send_lock)
        if cur["trial_id"] != prev_trial_id:
            seen_new_trial = True
        key = (cur["phase_name"], cur["active_joint"], cur["amplitude_deg"], cur["repeat_id"])
        if key != last_phase:
            print(
                f"trial={cur['trial_id']} phase={cur['phase_name']} joint={cur['active_joint']} "
                f"amp={cur['amplitude_deg']} rep={cur['repeat_id']} step_id={cur['step_id']} "
                f"reason={cur['reason']} faults={cur['faults']}",
                flush=True,
            )
            last_phase = key
        if cur["phase_name"] == "aborted":
            raise RuntimeError(f"Robot aborted trial: {cur}")
        if seen_new_trial and cur["phase_name"] == target_done:
            return cur
        time.sleep(0.12)
    raise TimeoutError("Step trial exceeded host timeout")


def _run_remote_trial(host: str, joint_idx: int, amp_idx: int, repeats_one: bool, auto_recover: bool, timeout_s: float) -> dict:
    with socket.create_connection((host, 9999), timeout=2.0) as conn:
        conn.settimeout(2.0)
        base = _handshake(conn)
        stop_lease = threading.Event()
        send_lock = threading.Lock()

        def renew():
            while not stop_lease.wait(0.12):
                try:
                    with send_lock:
                        _request(conn, base, "KeepAlive")
                except OSError:
                    return

        worker = threading.Thread(target=renew, daemon=True)
        worker.start()
        try:
            return _run_trial_on_conn(conn, base, send_lock, joint_idx, amp_idx, repeats_one, auto_recover, timeout_s)
        except (OSError, ValueError, KeyboardInterrupt):
            try:
                with send_lock:
                    _request(conn, base, "Abort")
            except OSError:
                pass
            raise
        finally:
            stop_lease.set()
            worker.join()


def cmd_simple_action(args, action: str):
    with socket.create_connection((args.host, 9999), timeout=2.0) as conn:
        conn.settimeout(2.0)
        base = _handshake(conn)
        if action == "status":
            print(json.dumps(read_step_status(conn, base), indent=2))
        elif action == "abort":
            _request(conn, base, "Abort")
            print("Abort sent. Robot will hold last safe target without dropping stiffness.")
        elif action == "pause":
            _request(conn, base, "Pause")
            print("Pause sent. Robot will finish current return to q0 and hold in rest.")
        elif action == "reload_config":
            st = read_step_status(conn, base, "ReloadConfig")
            print("ReloadConfig sent:", json.dumps(st, indent=2))
        elif action == "recover":
            stop_lease = threading.Event()
            send_lock = threading.Lock()

            def renew():
                while not stop_lease.wait(0.12):
                    try:
                        with send_lock:
                            _request(conn, base, "KeepAlive")
                    except OSError:
                        return

            worker = threading.Thread(target=renew, daemon=True)
            try:
                with send_lock:
                    _request(conn, base, "KeepAlive", "Recover")
                worker.start()
                deadline = time.monotonic() + 40.0
                last_phase = None
                while time.monotonic() < deadline:
                    cur = read_step_status(conn, base, send_lock=send_lock)
                    if cur["phase_name"] != last_phase:
                        print(f"recover: phase={cur['phase_name']} reason={cur['reason']} faults={cur['faults']}", flush=True)
                        last_phase = cur["phase_name"]
                    if cur["phase_name"] == "finished":
                        print("Recovery complete (phase=finished).")
                        return
                    if cur["phase_name"] == "aborted" and cur["reason"] != 5:
                        raise RuntimeError(f"Recovery aborted: {cur}")
                    time.sleep(0.12)
                raise TimeoutError("Recovery timed out")
            finally:
                stop_lease.set()
                if worker.ident is not None:
                    worker.join()


def cmd_run_mode(args, mode: str):
    cfg = load_yaml_config(args.config)
    host = args.host or cfg["experiment"]["robot_ip"]
    joint_map = {name: i for i, name in enumerate(LEG_JOINTS)}

    if mode in ("single_step", "single_amplitude", "single_joint"):
        if args.joint not in joint_map:
            raise SystemExit(f"Unknown joint: {args.joint}. Valid: {LEG_JOINTS}")
        j_idx = joint_map[args.joint]
        amp_idx = -1 if mode == "single_joint" else int(args.amp_index)
        repeats_one = (mode == "single_step")
        timeout_s = 120.0 if mode != "single_joint" else 180.0
        res = _run_remote_trial(host, j_idx, amp_idx, repeats_one, auto_recover=True, timeout_s=timeout_s)
        print("Trial completed:", json.dumps(res))
        return

    # batch or resume (single persistent debug connection + continuous keepalive across all joints)
    if mode == "resume":
        session_dir = Path(args.session_dir)
        sess = json.loads((session_dir / "metadata/session.json").read_text(encoding="utf-8"))
        done = set(sess.get("completed_joints", []))
        trial_ids = list(sess.get("trial_ids", []))
    else:
        ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        session_dir = REPO_ROOT / "outputs" / f"nao_step_{cfg['experiment']['robot_name']}_{ts}_checkpoint"
        (session_dir / "metadata").mkdir(parents=True, exist_ok=True)
        done = set()
        trial_ids = []

    order = [j["name"] for j in cfg["joints"]]
    pending = [name for name in order if name not in done]
    print(f"Batch session checkpoint dir: {session_dir}", flush=True)
    print(f"Batch joints pending ({len(pending)}): {pending}", flush=True)

    with socket.create_connection((host, 9999), timeout=2.0) as conn:
        conn.settimeout(2.0)
        base = _handshake(conn)
        stop_lease = threading.Event()
        send_lock = threading.Lock()

        def renew():
            while not stop_lease.wait(0.12):
                try:
                    with send_lock:
                        _request(conn, base, "KeepAlive")
                except OSError:
                    return

        worker = threading.Thread(target=renew, daemon=True)
        worker.start()
        try:
            for idx_in_batch, j_name in enumerate(pending):
                is_last = (idx_in_batch + 1 == len(pending))
                print(f"\n=== Starting joint {idx_in_batch + 1}/{len(pending)}: {j_name} ===", flush=True)
                cur = _run_trial_on_conn(
                    conn, base, send_lock, joint_map[j_name], amp_idx=-1,
                    repeats_one=False, auto_recover=is_last, timeout_s=180.0
                )
                done.add(j_name)
                trial_ids.append(cur["trial_id"])
                checkpoint = {
                    "mode": mode,
                    "completed_joints": [j for j in order if j in done],
                    "remaining_joints": [j for j in order if j not in done],
                    "trial_ids": trial_ids,
                    "updated_utc": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
                }
                (session_dir / "metadata/session.json").write_text(json.dumps(checkpoint, indent=2), encoding="utf-8")
                print(f"Checkpoint saved ({len(done)}/{len(order)} completed, trial_id={cur['trial_id']})", flush=True)
                if not is_last and args.pause_between_joints:
                    ans = input("Joint complete (holding q0 in rest). Press Enter for next joint, or type 'recover' to stop: ").strip().lower()
                    if ans == "recover":
                        with send_lock:
                            _request(conn, base, "Recover")
                        break
            print(f"\nALL {len(done)}/{len(order)} JOINTS COMPLETED! trial_ids={trial_ids}", flush=True)
        except (OSError, ValueError, KeyboardInterrupt):
            try:
                with send_lock:
                    _request(conn, base, "Abort")
            except OSError:
                pass
            raise
        finally:
            stop_lease.set()
            worker.join()


def cmd_export(args):
    cfg = load_yaml_config(args.config)
    src = Path(args.input)
    if src.suffix == ".jsonl":
        rows = read_frames_from_jsonl(src)
        synthetic = any(r.get("synthetic_dry_run") for r in rows)
        sources = []
    else:
        rows = read_frames_from_bhuman_log(src, first_frame=args.first_frame, last_frame=args.last_frame)
        synthetic = False
        sources = [src]
    if not rows:
        raise SystemExit("No step-response Motion frames found in input!")
    ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path(args.output) if args.output else (REPO_ROOT / "outputs" / f"nao_step_{cfg['experiment']['robot_name']}_{ts}")
    integrity = export_dataset(rows, cfg, args.config, out_dir, out_dir.name, mode=args.mode, source_log_paths=sources, synthetic_dry_run=synthetic)
    print(f"Exported dataset -> {out_dir}")
    print(json.dumps(integrity, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_YAML)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_sync = sub.add_parser("sync_config")
    p_sync.add_argument("--robot-cfg", type=Path, default=ROBOT_CFG_PATH)

    p_dry = sub.add_parser("dry_run")
    p_dry.add_argument("--output-dir", type=Path, default=None)

    for action in ("status", "abort", "pause", "recover", "reload_config"):
        p = sub.add_parser(action)
        p.add_argument("--host", default="10.0.70.16")

    p_ss = sub.add_parser("single_step")
    p_ss.add_argument("--host", default=None)
    p_ss.add_argument("--joint", default="LKneePitch")
    p_ss.add_argument("--amp-index", type=int, default=0)

    p_sa = sub.add_parser("single_amplitude")
    p_sa.add_argument("--host", default=None)
    p_sa.add_argument("--joint", required=True)
    p_sa.add_argument("--amp-index", type=int, default=0)

    p_sj = sub.add_parser("single_joint")
    p_sj.add_argument("--host", default=None)
    p_sj.add_argument("--joint", required=True)

    p_bt = sub.add_parser("batch")
    p_bt.add_argument("--host", default=None)
    p_bt.add_argument("--pause-between-joints", action="store_true")

    p_rs = sub.add_parser("resume")
    p_rs.add_argument("--host", default=None)
    p_rs.add_argument("--session-dir", required=True)
    p_rs.add_argument("--pause-between-joints", action="store_true")

    p_ex = sub.add_parser("export")
    p_ex.add_argument("input", help="Path to B-Human .log or dry-run .jsonl")
    p_ex.add_argument("--output", default=None)
    p_ex.add_argument("--mode", default="step_response")
    p_ex.add_argument("--first-frame", type=int, default=None)
    p_ex.add_argument("--last-frame", type=int, default=None)

    args = parser.parse_args()
    if args.cmd == "sync_config":
        cmd_sync_config(args)
    elif args.cmd == "dry_run":
        cmd_dry_run(args)
    elif args.cmd in ("status", "abort", "pause", "recover", "reload_config"):
        cmd_simple_action(args, args.cmd)
    elif args.cmd in ("single_step", "single_amplitude", "single_joint", "batch", "resume"):
        cmd_run_mode(args, args.cmd)
    elif args.cmd == "export":
        cmd_export(args)


if __name__ == "__main__":
    main()
