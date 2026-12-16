#!/usr/bin/env python3
"""Summarize observed active policy segments in PX4 ULogs (requires pyulog and numpy).

Usage: python3 Tools/bench_test/policy_control_log.py flight.ulg [other.ulg ...]

Coverage spans the first through last observed control in each active segment.
Missing activation boundaries outside that span cannot be recovered. Native intervals
are producer measurements on retained native rows. Motor comparisons use the exact
pair of gyro and command timestamps shared by the trace and actuator_motors instance 0.
UAV Delta native input coverage uses recorded active native control rows as its
denominator. It checks the logged observation and action, without running the GRU.
Legacy *_input topics identify active segments but cannot establish step coverage.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from pyulog import ULog


POLICIES = ("uav_delta", "raptor")
ACTION_FIELDS = [f"action[{i}]" for i in range(4)]
OBSERVATION_FIELDS = [f"observation[{i}]" for i in range(25)]
TRACE_FIELDS = ["timestamp", "timestamp_sample", "active", "control_sequence",
                "native_sequence", "native_step", "control_interval_us", "native_interval_us",
                "inference_start", "inference_end", *ACTION_FIELDS]


def distribution(values):
    values = np.asarray(values)
    values = values[np.isfinite(values)]
    if not values.size:
        return None
    median, p95, p99 = np.percentile(values, [50, 95, 99])
    return dict(n=int(values.size), median=float(median), p95=float(p95),
                p99=float(p99), max=float(values.max()))


def active_segments(data):
    active = np.asarray(data["active"], dtype=bool)
    if not len(active):
        return
    cut = (active[1:] != active[:-1]) | (np.diff(data["timestamp"].astype(np.int64)) <= 0)
    if "control_sequence" in data:
        # A module restart or counter wrap starts a fresh comparison window.
        cut |= np.diff(data["control_sequence"].astype(np.int64)) <= 0
    if "reset_sequence" in data:
        # The logger can miss all the inactive rows between two activations.
        cut |= data["reset_sequence"][1:] != data["reset_sequence"][:-1]
    edges = np.r_[0, np.flatnonzero(cut) + 1, len(active)]
    for begin, end in zip(edges[:-1], edges[1:]):
        if active[begin]:
            yield slice(begin, end)


def log_rate(data):
    timestamps = data["timestamp"].astype(np.int64)
    n = len(timestamps)
    if n < 2 or timestamps[-1] <= timestamps[0]:
        return None
    return float((n - 1) * 1e6 / (timestamps[-1] - timestamps[0]))


def unique_motor_rows(motors):
    if motors is None or "timestamp_sample" not in motors:
        return {}
    rows = {}
    for i, key in enumerate(zip(motors["timestamp_sample"], motors["timestamp"])):
        rows[key] = -1 if key in rows else i
    return rows


def active_native_rows(data):
    rows = {}
    if data is None or not all(k in data for k in ("timestamp_sample", "active", "native_step")):
        return rows
    for i in np.flatnonzero(data["active"] & data["native_step"]):
        sample = data["timestamp_sample"][i]
        rows[sample] = -1 if sample in rows else i
    return rows


def native_input_alignment(segment, inputs, input_rows, control_rows):
    native = segment["native_step"].astype(bool)
    samples = segment["timestamp_sample"][native]
    result = {"recorded_native_controls": len(samples), "input_topic_present": inputs is not None}
    if inputs is None:
        result.update(missing_input_rows=len(samples), matched_rows=0,
                      matched_pct_of_recorded_native=0.0 if len(samples) else None)
        return result
    missing = [k for k in ["timestamp_sample", "active", "native_step", *OBSERVATION_FIELDS, *ACTION_FIELDS]
               if k not in inputs]
    if missing:
        result["missing_input_fields"] = missing
        return result
    indices = np.array([input_rows.get(s, -2) for s in samples], dtype=int)
    valid_sample = samples != 0
    ambiguous = valid_sample & ((indices == -1) | np.array([control_rows[s] == -1 for s in samples], dtype=bool))
    unique = valid_sample & ~ambiguous & (indices >= 0)
    rows = indices[unique]
    observations = np.column_stack([inputs[k][rows] for k in OBSERVATION_FIELDS])
    actions = np.column_stack([inputs[k][rows] for k in ACTION_FIELDS])
    expected = np.column_stack([segment[k][native][unique] for k in ACTION_FIELDS])
    finite = np.isfinite(observations).all(axis=1) & np.isfinite(actions).all(axis=1) & np.isfinite(expected).all(axis=1)
    # Both messages store the same clipped float32 policy action.
    equal = (actions == expected).all(axis=1)
    matched = int((finite & equal).sum())
    result.update(invalid_sample_rows=int((~valid_sample).sum()),
                  missing_input_rows=int((valid_sample & ~ambiguous & (indices == -2)).sum()),
                  ambiguous_rows=int(ambiguous.sum()), nonfinite_rows=int((~finite).sum()),
                  action_mismatch_rows=int((finite & ~equal).sum()), matched_rows=matched,
                  matched_pct_of_recorded_native=100 * matched / len(samples) if len(samples) else None)
    return result


def checkpoint_ids(data):
    known = data["checkpoint_crc_valid"].astype(bool)
    return {"checkpoint_crc32_hex": [f"{int(crc):08x}" for crc in np.unique(data["checkpoint_crc32"][known])],
            "unidentified_checkpoint_rows": int((~known).sum())}


def command_stats(data, valid, action, motor_rows, motors):
    sample = data["timestamp_sample"].astype(np.int64)
    command = data["command_timestamp"].astype(np.int64)
    published = command > 0
    timed = valid & published & (command >= data["inference_end"].astype(np.int64))
    result = {
        "rows_without_published_command": int((~published).sum()),
        "published_command_rows": int(published.sum()),
        "invalid_command_timing_rows": int((published & ~timed).sum()),
        "sample_to_published_command_us": distribution((command - sample)[timed]),
        "motor_topic_present": motors is not None,
    }
    fields = [f"control[{i}]" for i in range(4)]
    if motors is None or not all(k in motors for k in ["timestamp_sample", *fields]):
        return result
    # -2 denotes an absent record; -1 an ambiguous pair of identical timestamps.
    rows = np.array([motor_rows.get(key, -2) for key in zip(sample[published], command[published])], dtype=int)
    unique = rows >= 0
    commands = np.column_stack([motors[k][rows[unique]] for k in fields])
    expected = (action[published][unique][:, [0, 2, 3, 1]] + 1) / 2
    same_action = np.isclose(commands, expected, atol=1e-6, rtol=0).all(axis=1)
    result.update({
        "published_without_motor_record": int((rows == -2).sum()),
        "ambiguous_motor_timestamp_pairs": int((rows == -1).sum()),
        "motor_action_mismatches": int((~same_action).sum()),
        "motor_matched_rows": int(same_action.sum()),
    })
    return result


def summarize_trace(data, motor_rows, motors):
    seq = data["control_sequence"].astype(np.int64)
    seq_delta = np.diff(seq)
    produced = int(seq[-1] - seq[0]) + 1
    consecutive = seq_delta == 1
    action = np.column_stack([data[field] for field in ACTION_FIELDS])
    native = data["native_step"].astype(bool)
    control_dt = data["control_interval_us"]
    native_dt = data["native_interval_us"][native]
    timestamp = data["timestamp"].astype(np.int64)
    sample = data["timestamp_sample"].astype(np.int64)
    start = data["inference_start"].astype(np.int64)
    end = data["inference_end"].astype(np.int64)
    valid = (sample > 0) & (sample <= timestamp) & (timestamp <= start) & (start <= end)
    duration_us = int(timestamp[-1] - timestamp[0])

    result = {
        "controls_in_span": produced, "missing_control_records": produced - len(seq),
        "control_coverage_pct": 100 * len(seq) / produced,
        "source_control_hz": (produced - 1) * 1e6 / duration_us if duration_us else None,
        "native_steps_after_first": (int(data["native_sequence"][-1]) - int(data["native_sequence"][0])) % (1 << 32),
        "observed_native_after_first": int(native[1:].sum()),
        "control_interval_us": distribution(control_dt[control_dt > 0]),
        "native_interval_us": distribution(native_dt[native_dt > 0]),
        "invalid_timing_rows": int((~valid).sum()),
        "sample_to_run_us": distribution(timestamp[valid] - sample[valid]),
        "executor_duration_us": distribution(end[valid] - start[valid]),
        "consecutive_action_pairs": int(consecutive.sum()),
        "abs_action_step_pooled_4_rotors": distribution(np.abs(np.diff(action, axis=0)[consecutive])),
    }
    if "run_sequence" in data:
        runs = ((int(data["run_sequence"][-1]) - int(data["run_sequence"][0])) % (1 << 32)) + 1
        result["callbacks_in_span"] = runs
        result["callbacks_without_completed_control"] = runs - produced
    if "reset_sequence" in data:
        result["reset_sequence"] = int(data["reset_sequence"][0])
    finite_action = action[np.isfinite(action).all(axis=1)]
    result["finite_action_rows"] = len(finite_action)
    if len(finite_action):
        # A retained control step counts once even if several rotors hit a rail.
        at_rail = np.abs(finite_action) >= 1 - 1e-6
        result["action_saturated_step_pct"] = float(at_rail.any(axis=1).mean() * 100)
        result["action_saturated_rotor_pct"] = (at_rail.mean(axis=0) * 100).tolist()
    gyro_fields = [f"angular_velocity[{i}]" for i in range(3)]
    if all(k in data for k in gyro_fields):
        gyro = np.column_stack([data[k] for k in gyro_fields]).astype(np.float64)
        gyro = gyro[np.isfinite(gyro).all(axis=1)]
        result["finite_gyro_rows"] = len(gyro)
        if len(gyro):
            result["gyro_rms_frd_rad_s"] = np.sqrt(np.mean(gyro ** 2, axis=0)).tolist()
    if "checkpoint_crc_valid" in data and "checkpoint_crc32" in data:
        result.update(checkpoint_ids(data))
    if "command_timestamp" in data:
        result.update(command_stats(data, valid, action, motor_rows, motors))
    return result


def summarize_policy(topics, policy, motor_rows):
    name = policy + "_control"
    if (name, 0) not in topics:
        name = policy + "_input"
    data = topics.get((name, 0))
    if data is None:
        return {"topic": None, "segments": []}
    missing = [k for k in TRACE_FIELDS if k not in data]
    report = {"topic": name, "missing_trace_fields": missing, "segments": []}
    if "active" not in data or "timestamp" not in data:
        return report
    if "checkpoint_crc_valid" in data and "checkpoint_crc32" in data:
        report.update(checkpoint_ids(data))
    if "command_timestamp" in data:
        active = data["active"].astype(bool)
        published = data["command_timestamp"] != 0
        report["inactive_rows_without_command"] = int((~active & ~published).sum())
        report["inactive_rows_with_command"] = int((~active & published).sum())
    if name == "uav_delta_control":
        inputs = topics.get(("uav_delta_input", 0))
        input_rows = active_native_rows(inputs)
        control_rows = active_native_rows(data)
    for span in active_segments(data):
        segment = {k: v[span] for k, v in data.items()}
        ts = segment["timestamp"]
        stats = {"start_us": int(ts[0]), "end_us": int(ts[-1]), "logged_rows": len(ts),
                 "logged_hz": log_rate(segment)}
        if not missing:
            stats.update(summarize_trace(segment, motor_rows, topics.get(("actuator_motors", 0))))
            if name == "uav_delta_control":
                stats["native_input_alignment"] = native_input_alignment(segment, inputs, input_rows, control_rows)
        report["segments"].append(stats)
    return report


def summarize_file(path):
    names = ["actuator_motors", "actuator_outputs", "vehicle_angular_velocity", "logger_status"]
    names += [p + suffix for p in POLICIES for suffix in ("_control", "_input")]
    ulog = ULog(str(path), names)
    topics = {(d.name, d.multi_id): d.data for d in ulog.data_list}
    motor_rows = unique_motor_rows(topics.get(("actuator_motors", 0)))
    report = {
        "file": str(path), "file_corrupt": bool(ulog.file_corruption),
        "ulog_dropout_events": len(ulog.dropouts),
        "full_log_observed_hz": {f"{name}[{instance}]": log_rate(data)
                                 for (name, instance), data in sorted(topics.items())},
        "policies": {policy: summarize_policy(topics, policy, motor_rows) for policy in POLICIES},
    }
    status = topics.get(("logger_status", 0))
    if status is not None and all(k in status for k in ("message_gaps", "type", "is_logging")):
        mask = (status["type"] == 0) & status["is_logging"].astype(bool)
        gaps = status["message_gaps"][mask].astype(np.int64)
        if len(gaps) >= 2 and np.all(np.diff(gaps) >= 0):
            report["global_full_rate_gap_events_between_status_samples"] = int(gaps[-1] - gaps[0])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+")
    args = parser.parse_args()
    print(json.dumps([summarize_file(path) for path in args.logs], indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
