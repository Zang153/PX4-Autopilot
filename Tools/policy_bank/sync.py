from __future__ import annotations

import argparse
import json
from pathlib import Path

from .gazebo import generate_catalog
from .registry import import_state


def synchronize(state, px4_root, workspace=None, local_host="PC2", source_resolver=None):
    mirror_catalog = None
    if workspace is not None:
        candidate = Path(workspace).expanduser() / "config/raw3_policies.json"
        if candidate.is_file():
            mirror_catalog = candidate
    result = import_state(
        state,
        px4_root,
        local_host=local_host,
        source_resolver=source_resolver,
        mirror_catalog=mirror_catalog,
    )
    generated = ()
    if workspace is not None:
        generated = generate_catalog(Path(px4_root).expanduser() / "policy_bank/manifest.json", workspace)
    return result, generated


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m policy_bank.sync")
    parser.add_argument("--state", type=Path, required=True, help="dashboard /api/state JSON snapshot")
    parser.add_argument("--px4-root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--workspace", type=Path, default=Path.home() / "uav_ws")
    parser.add_argument("--local-host", default="PC2")
    args = parser.parse_args(argv)
    state = json.loads(args.state.expanduser().read_text())
    result, generated = synchronize(state, args.px4_root, args.workspace, args.local_host)
    print(json.dumps({
        "registry": result.total,
        "validated": result.validated,
        "pending": result.pending,
        "out_of_scope": result.out_of_scope,
        "gazebo": len(generated),
        "gazebo_ids": [entry.id for entry in generated],
        "tar_slots": result.tar_slots,
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
