from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path

from uav_policy_control.c100_policy import C100_OBSERVATION_SPEC
from uav_policy_control.policy_cli import _verify_checkpoint

from .short_names import allocate_short_names

SCHEMA = "uav_raw3_h32_policy_registry_v1"
ROTOR = "raptor_crazyflie_flu_v1"
ID_PATTERN = re.compile(r"^[a-z][a-z0-9_-]*$")
SHA256_PATTERN = re.compile(r"^[0-9a-f]{64}$")
ALIASES = {
    "p04_best": ["c100_best"],
    "p04_final": ["c100_final"],
    "s08_best": ["s0_best"],
}


@dataclass(frozen=True)
class ImportResult:
    total: int
    validated: int
    pending: int
    out_of_scope: int
    gazebo_ids: list[str]
    tar_slots: list[int]


def _copy_source(source_host, source_path, destination, local_host, source_resolver):
    if source_resolver is not None:
        source_resolver(source_host, source_path, destination)
        return
    if source_host == local_host:
        shutil.copyfile(source_path, destination)
        return
    subprocess.run(
        [
            "scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10",
            f"{source_host}:{source_path}", str(destination),
        ],
        check=True,
        timeout=60,
    )


def _entry(run, role, checkpoint, destination, local_host, source_resolver, mirrors, deployments, short_names):
    run_id = run["id"].lower()
    policy_id = f"{run_id}_{role}"
    if not ID_PATTERN.fullmatch(policy_id):
        raise ValueError(f"invalid policy id: {policy_id}")
    source_path = checkpoint["path"]
    sha256 = checkpoint["sha256"]
    if not SHA256_PATTERN.fullmatch(sha256):
        raise ValueError(f"invalid checkpoint sha256 for {policy_id}")
    relative = f"policy_bank/checkpoints/{run_id}/{role}.pt"
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_suffix(".pt.tmp")
    source_host = run.get("host") or checkpoint.get("source_host")
    if not source_host:
        raise ValueError(f"missing source_host for {policy_id}")
    if destination.exists():
        if hashlib.sha256(destination.read_bytes()).hexdigest() != sha256:
            raise ValueError(f"destination checkpoint differs for {policy_id}")
    else:
        try:
            mirror = mirrors.get(sha256)
            if mirror is not None and hashlib.sha256(mirror.read_bytes()).hexdigest() == sha256:
                shutil.copyfile(mirror, temporary)
            else:
                _copy_source(source_host, source_path, temporary, local_host, source_resolver)
            if hashlib.sha256(temporary.read_bytes()).hexdigest() != sha256:
                raise ValueError(f"source checkpoint sha256 mismatch for {policy_id}")
            os.replace(temporary, destination)
        finally:
            temporary.unlink(missing_ok=True)
    actual = hashlib.sha256(destination.read_bytes()).hexdigest()
    if actual != sha256:
        raise ValueError(f"checkpoint sha256 mismatch for {policy_id}")
    golden_actions = _verify_checkpoint(destination, sha256)
    evaluations = checkpoint.get("evaluations") or []
    if not isinstance(evaluations, list) or any(
        not isinstance(evaluation, dict) or evaluation.get("sha256") != sha256
        for evaluation in evaluations
    ):
        raise ValueError(f"final90 checkpoint sha256 mismatch for {policy_id}")
    validated = bool(evaluations)
    package = checkpoint.get("package") or deployments.get(sha256) or {}
    short_id = short_names.get(run_id, {}).get("short_id")
    manual_review = bool(short_names.get(run_id, {}).get("gazebo_review"))
    aliases = list(ALIASES.get(policy_id, []))
    if short_id is not None:
        aliases.append(f"{short_id.lower()}_{role}")
    display_id = short_id or ALIASES.get(policy_id, [run_id])[0]
    display_name = f"{display_id.upper()} {role.capitalize()} 25D"
    if not validated and manual_review:
        display_name += " · Final90 pending"
    return {
        "id": policy_id,
        "run_id": run_id,
        "role": role,
        "display_name": display_name,
        "short_id": short_id,
        "backend": "raw3_h32",
        "checkpoint": relative,
        "sha256": sha256,
        "airframe": "mujoco_uav_delta",
        "enabled": True,
        "profiles": ["all"],
        "aliases": aliases,
        "source": {
            "source_host": source_host,
            "source_path": source_path,
            "run": run["id"],
            "role": role,
            "teachers": run.get("teachers"),
            "epochs": run.get("epochs"),
            "training_id": run.get("id"),
        },
        "verification": {
            "status": "verified",
            "obs_dim": 25,
            "act_dim": 4,
            "hidden_dim": 32,
            "rotor_convention": ROTOR,
            "observation_spec": C100_OBSERVATION_SPEC,
            "observations": ["zeros25", "linspace25"],
            "golden_actions": golden_actions,
        },
        "final90_status": "validated" if validated else "pending",
        "final90_evidence": [
            {
                key: evaluation.get(key)
                for key in ("eval_host", "eval_root", "label", "record_source", "sha256")
            }
            for evaluation in evaluations
        ],
        "gazebo_status": "ready" if validated else ("manual_test" if manual_review else "pending"),
        "tar_status": "banked" if package else ("pending" if validated else "blocked"),
        "tar_slot": package.get("slot"),
        "tar_package_id": package.get("package_id"),
        "flight_eligible": False,
    }


def _is_raw3_h32_run(run):
    config = run.get("config") or {}
    if config.get("hidden_dim") != 32:
        return False
    profile = config.get("delta_observation_profile")
    if profile is not None and profile != "q_raw":
        return False
    student = run.get("student") or {}
    arch = student.get("architecture")
    if arch is not None and arch not in ("GRU", "GRU H32"):
        return False
    joint_dim = student.get("joint_dim")
    if joint_dim is not None and joint_dim != 3:
        return False
    return True


def import_state(state, px4_root, local_host="PC2", source_resolver=None, mirror_catalog=None):
    root = Path(px4_root).expanduser().resolve()
    short_names = allocate_short_names(state, root)
    deployments = {}
    sd_manifest = root / "policy_bank/sd_manifest.json"
    if sd_manifest.exists():
        for package in json.loads(sd_manifest.read_text())["policies"]:
            deployments[package["checkpoint_sha256"]] = {
                "slot": package["slot"],
                "package_id": package["package_id"],
            }
    mirrors = {}
    if mirror_catalog is not None:
        catalog_path = Path(mirror_catalog).expanduser().resolve()
        workspace = catalog_path.parent.parent
        catalog = json.loads(catalog_path.read_text())
        for entry in catalog["policies"]:
            relative = Path(entry["checkpoint"])
            if relative.is_absolute() or ".." in relative.parts:
                raise ValueError("mirror checkpoint escapes its workspace")
            mirrors[entry["sha256"]] = workspace / relative
    entries = []
    identifiers = set()
    hashes = set()
    out_of_scope = 0
    for run in state.get("runs", []):
        if run.get("status") != "completed":
            continue
        if not _is_raw3_h32_run(run):
            out_of_scope += sum(
                role in run.get("checkpoints", {}) for role in ("best", "final")
            )
            continue
        for role in ("best", "final"):
            checkpoint = run.get("checkpoints", {}).get(role)
            if checkpoint is None:
                continue
            policy_id = f"{run['id'].lower()}_{role}"
            if policy_id in identifiers:
                raise ValueError(f"duplicate policy id: {policy_id}")
            if checkpoint["sha256"] in hashes:
                raise ValueError(f"duplicate checkpoint sha256: {checkpoint['sha256']}")
            destination = root / "policy_bank/checkpoints" / run["id"].lower() / f"{role}.pt"
            entries.append(
                _entry(
                    run, role, checkpoint, destination, local_host,
                    source_resolver, mirrors, deployments, short_names,
                )
            )
            identifiers.add(policy_id)
            hashes.add(checkpoint["sha256"])
    reserved_ids = {
        f"{run['id'].lower()}_{role}"
        for run in state.get("runs", [])
        if run.get("status") == "completed"
        for role in ("best", "final")
        if role in run.get("checkpoints", {})
    }
    controller_names = set()
    for entry in entries:
        for name in (entry["id"], *entry["aliases"]):
            if name in controller_names or (name in reserved_ids and name != entry["id"]):
                raise ValueError(f"duplicate policy alias: {name}")
            controller_names.add(name)
    manifest = {"schema": SCHEMA, "policies": entries}
    manifest_path = root / "policy_bank/manifest.json"
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    temporary = manifest_path.with_suffix(".tmp")
    temporary.write_text(json.dumps(manifest, indent=2, ensure_ascii=False, sort_keys=True) + "\n")
    os.replace(temporary, manifest_path)
    validated = sum(entry["final90_status"] == "validated" for entry in entries)
    return ImportResult(
        total=len(entries),
        validated=validated,
        pending=len(entries) - validated,
        out_of_scope=out_of_scope,
        gazebo_ids=[
            entry["id"]
            for entry in entries
            if entry["gazebo_status"] in ("ready", "manual_test")
        ],
        tar_slots=sorted(
            entry["tar_slot"] for entry in entries if entry["tar_slot"] is not None
        ),
    )
