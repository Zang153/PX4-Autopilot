from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

from uav_policy_catalog.catalog import PolicyEntry, load_catalog, write_catalog

from .registry import SCHEMA


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def generate_catalog(
    manifest_path,
    workspace,
    previous_catalog=None,
) -> tuple[PolicyEntry, ...]:
    manifest_path = Path(manifest_path).expanduser().resolve()
    workspace = Path(workspace).expanduser().resolve()
    manifest = json.loads(manifest_path.read_text())
    if manifest.get("schema") != SCHEMA:
        raise ValueError("unsupported policy registry schema")
    px4_root = manifest_path.parent.parent
    registry_by_hash = {
        value["sha256"]: px4_root / value["checkpoint"]
        for value in manifest["policies"]
    }
    previous_path = (
        Path(previous_catalog).expanduser().resolve()
        if previous_catalog is not None
        else workspace / "config/raw3_policies.json"
    )
    previous = load_catalog(previous_path) if previous_path.is_file() else ()
    active_paths = {
        workspace / "models/student_policies" / value["id"] / f"{value['role']}.pt"
        for value in manifest["policies"]
        if value["final90_status"] == "validated" and value["gazebo_status"] == "ready"
    }
    stale = []
    for entry in previous:
        source = workspace / entry.checkpoint
        if source in active_paths:
            continue
        checkpoint = registry_by_hash.get(entry.sha256)
        if checkpoint is None or not (source.exists() or source.is_symlink()):
            continue
        if _sha256(source) != entry.sha256 or _sha256(checkpoint) != entry.sha256:
            raise ValueError(f"refusing to remove unverified checkpoint: {source}")
        stale.append((source, checkpoint))

    entries = []
    entry_checkpoints = {}
    for value in manifest["policies"]:
        if value["final90_status"] != "validated" or value["gazebo_status"] != "ready":
            continue
        policy_id = value["id"]
        role = value["role"]
        if role not in ("best", "final"):
            raise ValueError(f"unsupported policy role: {role}")
        checkpoint = (px4_root / value["checkpoint"]).resolve()
        entry_checkpoints[policy_id] = checkpoint
        sha256 = _sha256(checkpoint)
        if sha256 != value["sha256"]:
            raise ValueError(f"registry checkpoint sha256 mismatch for {policy_id}")
        relative = Path("models/student_policies") / policy_id / f"{role}.pt"
        destination = workspace / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        link_target = os.path.relpath(checkpoint, destination.parent)
        if not (
            destination.is_symlink()
            and os.readlink(destination) == link_target
        ):
            if destination.exists() and _sha256(destination) != sha256:
                raise ValueError(f"workspace checkpoint differs for {policy_id}")
            temporary = destination.with_suffix(".pt.tmp")
            temporary.unlink(missing_ok=True)
            os.symlink(link_target, temporary)
            os.replace(temporary, destination)
        source = dict(value["source"])
        source["registry_checkpoint"] = value["checkpoint"]
        entries.append(PolicyEntry(
            id=policy_id,
            display_name=value["display_name"],
            backend=value["backend"],
            checkpoint=str(relative),
            sha256=sha256,
            airframe=value["airframe"],
            enabled=value["enabled"],
            profiles=tuple(value["profiles"]),
            aliases=tuple(value["aliases"]),
            source=source,
            verification=value["verification"],
        ))
    for entry in entries:
        checkpoint = entry_checkpoints[entry.id]
        for alias in entry.aliases:
            destination = (
                workspace / "models/student_policies" / alias / Path(entry.checkpoint).name
            )
            destination.parent.mkdir(parents=True, exist_ok=True)
            link_target = os.path.relpath(checkpoint, destination.parent)
            if destination.is_symlink() and os.readlink(destination) == link_target:
                continue
            if destination.exists() and _sha256(destination) != entry.sha256:
                raise ValueError(f"workspace checkpoint differs for {alias}")
            temporary = destination.with_suffix(".pt.tmp")
            temporary.unlink(missing_ok=True)
            os.symlink(link_target, temporary)
            os.replace(temporary, destination)
    for source, checkpoint in stale:
        link_target = os.path.relpath(checkpoint.resolve(), source.parent)
        if source.is_symlink() and os.readlink(source) == link_target:
            continue
        temporary = source.with_suffix(".pt.tmp")
        temporary.unlink(missing_ok=True)
        os.symlink(link_target, temporary)
        os.replace(temporary, source)
    write_catalog(workspace / "config/raw3_policies.json", entries)
    return tuple(entries)
