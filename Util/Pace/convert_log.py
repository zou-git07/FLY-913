"""Extract a selected Motion interval from an original B-Human log without modifying it."""
import argparse
import csv
import json
import math
import shutil
from pathlib import Path

import numpy as np

# B-Human enum order, including two slots with no independent NAO servo.
JOINTS = (
    "HeadYaw", "HeadPitch", "WaistYaw", "LShoulderPitch", "LShoulderRoll", "LElbowYaw",
    "LElbowRoll", "LWristYaw", "LHand", "RShoulderPitch", "RShoulderRoll", "RElbowYaw",
    "RElbowRoll", "RWristYaw", "RHand", "LHipYawPitch", "LHipRoll", "LHipPitch",
    "LKneePitch", "LAnklePitch", "LAnkleRoll", "RHipYawPitch", "RHipRoll", "RHipPitch",
    "RKneePitch", "RAnklePitch", "RAnkleRoll",
)
WIRE_ANGLES = tuple(i for i, name in enumerate(JOINTS)
                    if name not in ("WaistYaw", "RHipYawPitch", "LHand", "RHand"))
STATES = ("IDLE", "PREPARE", "MOVE_TO_INITIAL_POSE", "STABLE_CHECK", "PRE_RECORD",
          "EXCITATION", "RETURN_TO_INITIAL_POSE", "POST_RECORD", "FINISHED", "ABORT", "ERROR")


def vector(record, axes):
    return [getattr(record, axis) for axis in axes]


def joint_value(record, index):
    name = JOINTS[index]
    return getattr(record, name[0].lower() + name[1:])


def extract(path, first, last):
    from logs import Log

    log = Log(str(path))
    for frame in log:
        if frame.thread != "Motion" or "PaceLoLAExchange" not in frame:
            continue
        exchange = frame["PaceLoLAExchange"]
        if not first <= exchange.sensorSequence <= last:
            continue
        if exchange.receiveUs <= 0:
            raise ValueError("Selected interval has no hardware receive timestamp")
        sender = frame["PaceMotionFrame"]
        radial = frame["JointSensorData"]
        calibration = frame["JointCalibration"]
        raw_imu = frame["RawInertialSensorData"]
        inertial = frame["InertialData"]
        generated = (sender.ownsRequest and sender.frameTime == exchange.motionFrameTime)
        fsr = frame["FsrSensorData"]
        system = frame["SystemSensorData"]
        support = frame["FootSupport"]
        health = frame["MotionRobotHealth"]
        yield dict(
            frame_id=exchange.sensorSequence, receive_s=exchange.receiveUs / 1e6,
            send_begin_s=exchange.sendBeginUs / 1e6, send_end_s=exchange.sendEndUs / 1e6,
            motion_frame_s=exchange.motionFrameTime / 1e3,
            fresh_feedback=exchange.freshFeedback, complete_send=exchange.completeSend,
            state=STATES[sender.state] if sender.frameTime == exchange.motionFrameTime else "PASSIVE",
            reason=sender.reason if sender.frameTime == exchange.motionFrameTime else None,
            experiment_time_s=sender.experimentTime if generated else None,
            trial_joint_index=getattr(sender, "activeTrialIndex", None) if generated else None,
            envelope=sender.envelope if generated else None,
            frequency_hz=sender.frequencyHz if generated else None,
            actual=[joint_value(exchange.rawPosition, i) for i in WIRE_ANGLES],
            sent=[joint_value(exchange.rawTarget, i) if exchange.completeSend else None for i in WIRE_ANGLES],
            generated=[joint_value(sender.generated.angles, i) if generated else None for i in WIRE_ANGLES],
            offsets=[joint_value(calibration.offsets, i) for i in WIRE_ANGLES],
            stiffness=[joint_value(exchange.normalizedStiffness, i) if exchange.completeSend else None for i in WIRE_ANGLES],
            current=[joint_value(radial.currents, i) * .001 if exchange.freshFeedback else None for i in WIRE_ANGLES],
            temperature=[joint_value(radial.temperatures, i) if exchange.freshFeedback else None for i in WIRE_ANGLES],
            status=[joint_value(radial.status, i) if exchange.jointStatusAvailable and exchange.freshFeedback else None
                    for i in WIRE_ANGLES],
            right_hip_alias=radial.angles.rHipYawPitch,
            gyro=vector(raw_imu.gyro, "xyz"), acc=vector(raw_imu.acc, "xyz"),
            torso=vector(inertial.angle, "xy"), fsr=vector(fsr.totals, ("left", "right")),
            ground_contact=frame["GroundContactState"].contact,
            foot_support=support.support, foot_support_trusted=support.trustedSupport,
            battery_level=system.batteryLevel, battery_current_a=system.batteryCurrent,
            motion_rate_hz=health.motionFrameRate, motion_frames_dropped=health.motionFramesDropped,
            motion_frame_lost_status=health.frameLostStatus,
        )


def quality(rows, joint_names):
    t = np.array([r["receive_s"] for r in rows])
    dt = np.diff(t)
    ids = np.array([r["frame_id"] for r in rows])
    actual, sent = (np.asarray([row[key] for row in rows], dtype=float)
                    for key in ("actual", "sent"))
    send_dt = np.diff([r["send_begin_s"] for r in rows])
    report = dict(
        frame_count=len(t), duration_s=float(t[-1] - t[0]),
        interval_s=dict(mean=float(dt.mean()), median=float(np.median(dt)),
                        std=float(dt.std()), maximum=float(dt.max())),
        repeated_time=int(np.sum(dt == 0)), reversed_time=int(np.sum(dt < 0)),
        missing_sequence_frames=int(np.maximum(np.diff(ids) - 1, 0).sum()),
        incomplete_sends=sum(not r["complete_send"] for r in rows),
        stale_feedback=sum(not r["fresh_feedback"] for r in rows),
        buffer_overflow_count=None,
        hip_alias_error_rad=float(np.max(np.abs(actual[:, joint_names.index("LHipYawPitch")] -
                                               [r["right_hip_alias"] for r in rows]))),
        ground_contact_frames=sum(r["ground_contact"] for r in rows),
        peak_fsr_kg=np.max([r["fsr"] for r in rows], axis=0).tolist(),
        torso_range_rad=np.ptp([r["torso"] for r in rows], axis=0).tolist(),
        gyro_peak_rad_s=np.max(np.abs([r["gyro"] for r in rows]), axis=0).tolist(),
        gyro_rms_rad_s=np.sqrt(np.mean(np.square([r["gyro"] for r in rows]), axis=0)).tolist(),
        acceleration_range_m_s2=np.ptp([r["acc"] for r in rows], axis=0).tolist(),
        joints={},
    )
    if all("motion_frames_dropped" in row for row in rows):
        report["motion_health_frames_dropped"] = sum(row["motion_frames_dropped"] for row in rows)
    for j, name in enumerate(joint_names):
        a, q = actual[:, j], sent[:, j]
        valid = np.isfinite(a) & np.isfinite(q)
        entry = dict(invalid_frames=int((~valid).sum()),
                     missing_status_frames=sum(r["status"][j] is None for r in rows))
        if valid.any():
            entry.update(actual_range_rad=[float(a[valid].min()), float(a[valid].max())],
                         target_range_rad=[float(q[valid].min()), float(q[valid].max())],
                         max_same_row_error_rad=float(np.abs(a[valid] - q[valid]).max()))
        if valid.all() and (send_dt > 0).all():
            velocity = np.diff(q) / send_dt
            entry["peak_target_velocity_rad_s"] = float(np.abs(velocity).max())
            if len(velocity) > 1:
                entry["peak_target_acceleration_rad_s2"] = float(
                    np.max(np.abs(np.diff(velocity) / ((send_dt[:-1] + send_dt[1:]) * .5))))
        for field in ("current", "temperature"):
            samples = np.asarray([r[field][j] for r in rows], dtype=float)
            samples = samples[np.isfinite(samples)]
            if samples.size:
                entry[f"{field}_min_max"] = [float(samples.min()), float(samples.max())]
                entry[f"{field}_end_minus_start"] = float(samples[-1] - samples[0])
        report["joints"][name] = entry
    return report


def sweep_slots(rows, joint_names):
    leg_names = tuple(name for name in joint_names if "Hip" in name or "Knee" in name or "Ankle" in name)
    by_slot = []
    for slot, name in enumerate(leg_names):
        selected = [row for row in rows if row["state"] == "EXCITATION" and row["trial_joint_index"] == slot]
        if not selected:
            continue
        valid = [row for row in selected if row["fresh_feedback"] and row["complete_send"]]
        column = joint_names.index(name)
        row = dict(slot=slot, joint=name, first_frame=selected[0]["frame_id"],
                   last_frame=selected[-1]["frame_id"], logged_frames=len(selected),
                   valid_frames=len(valid), span_s=selected[-1]["receive_s"] - selected[0]["receive_s"])
        if valid:
            ids = [r["frame_id"] for r in valid]
            row["missing_sequence_frames"] = int(np.maximum(np.diff(ids) - 1, 0).sum())
            times = np.asarray([r["receive_s"] for r in valid])
            if len(times) > 1:
                row["median_interval_s"] = float(np.median(np.diff(times)))
                row["max_interval_s"] = float(np.max(np.diff(times)))
            frequency = [r["frequency_hz"] for r in valid if r["frequency_hz"] is not None]
            if frequency:
                row["frequency_range_hz"] = [min(frequency), max(frequency)]
            inactive_columns = [joint_names.index(other) for other in leg_names if other != name]
            targets = np.asarray([r["sent"] for r in valid], dtype=float)
            row["max_other_leg_target_span_rad"] = float(np.max(np.ptp(targets[:, inactive_columns], axis=0)))
            for field in ("sent", "actual"):
                values = [r[field][column] for r in valid]
                row[f"{field}_range_rad"] = [min(values), max(values)]
        by_slot.append(row)
    return by_slot


def write_csv(path, header, rows):
    with path.open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def write_json(path, data):
    def finite(value):
        if isinstance(value, dict):
            return {key: finite(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [finite(item) for item in value]
        return None if isinstance(value, float) and not math.isfinite(value) else value

    with path.open("x") as stream:
        json.dump(finite(data), stream, indent=2, allow_nan=False)


def plots(folder, rows, names):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = np.asarray([row["receive_s"] for row in rows])
    t -= t[0]
    sent_t = np.asarray([r["send_begin_s"] - rows[0]["receive_s"] for r in rows])
    sent, actual = (np.asarray([row[key] for row in rows], dtype=float)
                    for key in ("sent", "actual"))
    stages = [
        f'{row["state"]} {row["trial_joint_index"] + 1}' if row["state"] == "EXCITATION"
        and row["trial_joint_index"] is not None and row["trial_joint_index"] >= 0 else row["state"]
        for row in rows
    ]
    boundaries = [0] + [i for i in range(1, len(t)) if stages[i] != stages[i - 1]] + [len(t)]

    def save(fig, axes, title, timeline=True):
        if timeline:
            for x in boundaries[1:-1]:
                axes.axvline(t[x], color="grey", alpha=.35)
            axes.set_xlabel("Sensor clock since start (s)")
        axes.set_title(title)
        fig.tight_layout()
        fig.savefig(folder / f"{title}.png", dpi=130)
        plt.close(fig)

    for title, values, unit in (
        ("tracking_error", actual - sent, "actual − target (rad), same exchange"),
        ("current", [r["current"] for r in rows], "A"),
        ("temperature", [r["temperature"] for r in rows], "°C"),
    ):
        fig, ax = plt.subplots(figsize=(11, 5))
        ax.plot(t, np.asarray(values, dtype=float), label=names)
        ax.set_ylabel(unit)
        ax.legend(ncols=3, fontsize=6)
        save(fig, ax, title)

    fig, grid = plt.subplots(8, 3, figsize=(13, 15), sharex=True)
    for i, ax in enumerate(grid.flat):
        if i == len(names):
            ax.axis("off")
            continue
        ax.plot(t, actual[:, i], label="encoder")
        ax.plot(sent_t, sent[:, i], label="wire")
        for x in boundaries[1:-1]:
            ax.axvline(t[x], color="grey", alpha=.35)
        ax.set_title(names[i], fontsize=8)
    grid.flat[0].legend(fontsize=7)
    fig.supxlabel("Host clock since first receive (s)")
    fig.supylabel("rad")
    fig.tight_layout()
    fig.savefig(folder / "target_and_feedback.png", dpi=130)
    plt.close(fig)
    for title, key, unit, labels in (
        ("frequency", "frequency_hz", "Hz", ["chirp"]),
        ("torso", "torso", "rad", ["roll", "pitch"]),
        ("gyro", "gyro", "rad/s", ["x", "y", "z"]),
        ("fsr", "fsr", "kg", ["left", "right"]),
    ):
        fig, ax = plt.subplots()
        ax.plot(t, np.asarray([r[key] for r in rows], dtype=float), label=labels)
        ax.set_ylabel(unit)
        ax.legend()
        save(fig, ax, title)
    fig, ax = plt.subplots()
    ax.hist(np.diff(t) * 1000, bins=30)
    ax.set_xlabel("Sensor interval (ms)")
    save(fig, ax, "period_distribution", timeline=False)
    fig, ax = plt.subplots()
    codes = tuple(dict.fromkeys(stages))
    ax.step(t, [codes.index(s) for s in stages], where="post")
    ax.set_yticks(range(len(codes)), codes)
    save(fig, ax, "experiment_states")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--first-frame", type=int, required=True)
    parser.add_argument("--last-frame", type=int, required=True)
    parser.add_argument("--metadata", type=Path, required=True, help="Operator-supplied run metadata JSON")
    parser.add_argument("--stationary-start", action="store_true", help="Export a validated replay segment")
    args = parser.parse_args()
    metadata = json.loads(args.metadata.read_text())
    rows = list(extract(args.log, args.first_frame, args.last_frame))
    if len(rows) < 2 or (rows[0]["frame_id"], rows[-1]["frame_id"]) != (args.first_frame, args.last_frame):
        parser.error("Both selected boundary frames must be present")
    names = tuple(JOINTS[i] for i in WIRE_ANGLES)
    report = quality(rows, names)
    slots = sweep_slots(rows, names)
    if slots:
        report["sweep_slots"] = slots
    args.output.mkdir(parents=True, exist_ok=False)
    raw, processed, reports, figures = [args.output / sub for sub in ("raw", "processed", "reports", "plots")]
    for directory in (raw, processed, reports, figures):
        directory.mkdir()
    shutil.copy2(args.log, raw / args.log.name)
    write_json(args.output / "metadata.json", {"operator_metadata": metadata, "joint_names": names,
               "angle_unit": "rad", "timestamp_unit": "s", "source_log": args.log.name,
               "coordinates": "LoLA wire axes and zero for actual and sent. Generated uses B-Human zero.",
               "current_unit": "A, JointSensorData.currents multiplied by 0.001"})
    write_json(reports / "quality.json", report)
    write_json(args.output / "safety_log.json", [
        {k: r[k] for k in ("frame_id", "receive_s", "state", "reason", "fresh_feedback", "complete_send")}
        for i, r in enumerate(rows) if i == 0 or r["state"] != rows[i-1]["state"]
        or not r["fresh_feedback"] or not r["complete_send"]
    ])
    keys = ("actual", "sent", "generated", "offsets", "stiffness", "current", "temperature", "status")
    write_csv(args.output / "joint_data.csv",
              ("frame_id", "receive_s", "send_begin_s", "send_end_s", "motion_frame_s", "state",
               "experiment_time_s", "trial_joint_index", "envelope", "frequency_hz", "joint", *keys),
              ((*[r[k] for k in ("frame_id", "receive_s", "send_begin_s", "send_end_s", "motion_frame_s",
                                "state", "experiment_time_s", "trial_joint_index", "envelope", "frequency_hz")],
                name, *[r[k][i] for k in keys]) for r in rows for i, name in enumerate(names)))
    write_csv(args.output / "imu_data.csv",
              ("frame_id", "receive_s", "gyro_x", "gyro_y", "gyro_z", "acc_x", "acc_y", "acc_z",
               "roll", "pitch", "left_fsr", "right_fsr", "contact", "foot_support", "support_trusted",
               "battery_level", "battery_current_a", "motion_rate_hz", "motion_frames_dropped",
               "motion_frame_lost_status"),
              ((r["frame_id"], r["receive_s"], *r["gyro"], *r["acc"], *r["torso"], *r["fsr"],
                *[r[k] for k in ("ground_contact", "foot_support", "foot_support_trusted",
                                  "battery_level", "battery_current_a", "motion_rate_hz",
                                  "motion_frames_dropped", "motion_frame_lost_status")]) for r in rows))
    plots(figures, rows, names)
    if args.stationary_start:
        if any(report[k] for k in ("missing_sequence_frames", "stale_feedback", "incomplete_sends")):
            parser.error("Quality outputs saved. The selected interval has missing or invalid exchanges.")
        if any(not row["receive_s"] <= row["send_begin_s"] <= row["send_end_s"] < following["receive_s"]
               for row, following in zip(rows, rows[1:])):
            parser.error("Quality outputs saved. A send overlaps the next receive or has invalid timing.")
        times = np.asarray([[r["receive_s"], r["send_begin_s"]] for r in rows])
        values = np.asarray([[r["actual"], r["sent"], r["stiffness"]] for r in rows])
        quaternion = np.asarray(metadata["fixture_quaternion_wxyz"], dtype=float)
        if (not np.isfinite(times).all() or np.any(np.diff(times, axis=0) <= 0) or
                np.any(np.diff(times, axis=0) > .018) or not np.isfinite(values).all() or
                np.any((values[:, 2] < 0) | (values[:, 2] > 1)) or quaternion.shape != (4,) or
                not np.isclose(np.linalg.norm(quaternion), 1, atol=1e-6)):
            parser.error("Quality outputs saved. The interval or fixture orientation is invalid for replay.")
        temporary = processed / "replay.pending"
        try:
            with temporary.open("x") as stream:
                header = dict(joint_names=names, timestamp_unit="s", angle_unit="rad", synthetic=False,
                              initial_velocity_rad_s=[0.] * len(names),
                              initial_velocity_basis="operator-confirmed stationary start",
                              fixture_quaternion_wxyz=metadata["fixture_quaternion_wxyz"])
                stream.write(json.dumps(header, allow_nan=False) + "\n")
                for r in rows:
                    stream.write(json.dumps(dict(timestamp=r["receive_s"], frame_id=r["frame_id"],
                                                command_send_timestamp=r["send_begin_s"],
                                                q_des=r["sent"], q_actual=r["actual"],
                                                stiffness=r["stiffness"]), allow_nan=False) + "\n")
            temporary.rename(processed / "replay.jsonl")
        finally:
            temporary.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
