from __future__ import annotations

import fcntl
import json
import os
import re
from contextlib import contextmanager
from pathlib import Path

SCHEMA = "uav_delta_short_policy_names_v1"
RUN_ID_PATTERN = re.compile(r"server-[0-9a-f]{8}")
SHORT_ID_PATTERN = re.compile(r"S([0-9]{2,})")
SHA256_PATTERN = re.compile(r"^[0-9a-f]{64}$")


def _path(px4_root):
    return Path(px4_root).expanduser().resolve() / "policy_bank/short_names.json"


@contextmanager
def _assignment_lock(px4_root):
    path = _path(px4_root)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.with_name(".short_names.lock").open("a+") as stream:
        fcntl.flock(stream.fileno(), fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(stream.fileno(), fcntl.LOCK_UN)


def _read_assignments(px4_root):
    path = _path(px4_root)
    if not path.exists():
        return []
    payload = json.loads(path.read_text())
    if payload.get("schema") != SCHEMA or not isinstance(payload.get("policies"), list):
        raise ValueError("unsupported short-name assignment schema")
    records = payload["policies"]
    run_ids = set()
    short_ids = set()
    for record in records:
        if not isinstance(record, dict):
            raise ValueError("short-name assignment must be an object")
        run_id = record.get("run_id")
        short_id = record.get("short_id")
        if not isinstance(run_id, str) or not RUN_ID_PATTERN.fullmatch(run_id):
            raise ValueError(f"invalid discovered run id: {run_id}")
        if not isinstance(short_id, str) or not SHORT_ID_PATTERN.fullmatch(short_id):
            raise ValueError(f"invalid short id: {short_id}")
        if "gazebo_review" in record and type(record["gazebo_review"]) is not bool:
            raise ValueError(f"gazebo_review must be boolean for {short_id}")
        if run_id in run_ids:
            raise ValueError(f"duplicate run id: {run_id}")
        if short_id in short_ids:
            raise ValueError(f"duplicate short id: {short_id}")
        run_ids.add(run_id)
        short_ids.add(short_id)
        checkpoints = record.get("checkpoints")
        if not isinstance(checkpoints, dict):
            raise ValueError(f"missing checkpoint binding for {short_id}")
        for role in ("best", "final"):
            sha256 = checkpoints.get(role)
            if not isinstance(sha256, str) or not SHA256_PATTERN.fullmatch(sha256):
                raise ValueError(f"invalid checkpoint sha256 for {short_id} {role}")
    return records


def load_assignments(px4_root):
    return {
        record["run_id"]: record
        for record in _read_assignments(px4_root)
    }


def _validate_state(records, state):
    runs = {run["id"]: run for run in state.get("runs", [])}
    workbench_short_ids = {
        run_id.upper()
        for run_id in runs
        if SHORT_ID_PATTERN.fullmatch(run_id.upper())
    }
    for record in records:
        short_id = record["short_id"]
        run_id = record["run_id"]
        if short_id in workbench_short_ids and run_id.lower() != short_id.lower():
            raise ValueError(f"short name already used by workbench: {short_id}")
        run = runs.get(run_id)
        if run is None:
            continue
        for role in ("best", "final"):
            actual = run.get("checkpoints", {}).get(role, {}).get("sha256")
            expected = record["checkpoints"][role]
            if actual is not None and actual != expected:
                raise ValueError(f"checkpoint sha256 mismatch for {run_id} {role}")


def _next_number(records, state):
    numbers = [
        int(match.group(1))
        for run in state.get("runs", [])
        if (match := SHORT_ID_PATTERN.fullmatch(run["id"].upper()))
    ]
    numbers.extend(
        int(SHORT_ID_PATTERN.fullmatch(record["short_id"]).group(1))
        for record in records
    )
    return max(numbers, default=0) + 1


def next_short_id(state, px4_root):
    with _assignment_lock(px4_root):
        records = _read_assignments(px4_root)
        _validate_state(records, state)
        return f"S{_next_number(records, state):02d}"


def allocate_short_names(state, px4_root):
    with _assignment_lock(px4_root):
        return _allocate_short_names(state, px4_root)


def _allocate_short_names(state, px4_root):
    records = _read_assignments(px4_root)
    _validate_state(records, state)
    assigned = {record["run_id"]: record for record in records}
    changed = False
    for run in state.get("runs", []):
        run_id = run["id"]
        if run.get("status") != "completed" or not RUN_ID_PATTERN.fullmatch(run_id):
            continue
        if run_id in assigned:
            continue
        short_id = f"S{_next_number(records, state):02d}"
        record = {
            "run_id": run_id,
            "short_id": short_id,
            "checkpoints": {
                role: run["checkpoints"][role]["sha256"]
                for role in ("best", "final")
            },
        }
        records.append(record)
        assigned[run_id] = record
        changed = True
    records.sort(key=lambda record: (
        int(SHORT_ID_PATTERN.fullmatch(record["short_id"]).group(1)),
        record["run_id"],
    ))
    _validate_state(records, state)
    payload = {
        "schema": SCHEMA,
        "policies": records,
    }
    serialized = json.dumps(payload, indent=2, ensure_ascii=False) + "\n"
    path = _path(px4_root)
    if changed or not path.exists() or path.read_text() != serialized:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(".json.tmp")
        temporary.write_text(serialized)
        os.replace(temporary, path)
    return assigned


def aliases_for_run(run_id, px4_root, role):
    if role not in ("best", "final"):
        raise ValueError(f"unsupported policy role: {role}")
    record = load_assignments(px4_root).get(run_id)
    if record is None:
        return []
    return [f"{record['short_id'].lower()}_{role}"]
