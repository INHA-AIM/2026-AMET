#!/usr/bin/env python3
"""Register a road Sem model only after every evaluation gate passes."""

from __future__ import annotations

import argparse
import hashlib
import shutil
import sys
from datetime import datetime
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "data_collection"))
import dataset_manifest  # noqa: E402


REQUIRED_GATES = {
    "boundary_p95_le_003",
    "outward_over_005_lt_0005",
    "connected_ge_099",
    "empty_zero",
    "safer_than_cv",
    "pt_ncnn_iou_ge_099",
}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def gates_pass(evaluation: dict) -> tuple[bool, list[str]]:
    gates = evaluation.get("gates", {})
    failed = sorted(name for name in REQUIRED_GATES if gates.get(name) is not True)
    return not failed, failed


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evaluation", required=True)
    parser.add_argument("--best", required=True)
    parser.add_argument("--ncnn", required=True)
    parser.add_argument("--version", default="v1_binary")
    args = parser.parse_args()

    evaluation_path = Path(args.evaluation).expanduser().resolve()
    evaluation = yaml.safe_load(evaluation_path.read_text(encoding="utf-8"))
    passed, failed = gates_pass(evaluation)
    if not passed:
        raise SystemExit(f"road model is not eligible; failed/missing gates: {', '.join(failed)}")
    best, ncnn = Path(args.best).expanduser().resolve(), Path(args.ncnn).expanduser().resolve()
    if not best.is_file() or not ncnn.is_dir() or not ncnn.name.endswith("_ncnn_model"):
        raise SystemExit("--best must be a file and --ncnn an existing *_ncnn_model directory")

    manifest_path = dataset_manifest.REPO_ROOT / "models" / "manifest.yaml"
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8")) or {}
    manifest.setdefault("schema_version", 1)
    artifacts = manifest.setdefault("artifacts", [])
    artifact_id = f"road-sem_{args.version}"
    if any(item.get("id") == artifact_id for item in artifacts):
        raise SystemExit(f"manifest id already exists: {artifact_id}")

    destination = dataset_manifest.REPO_ROOT / "models" / "road_segmentation" / args.version
    if destination.exists():
        raise SystemExit(f"refusing to overwrite registered model: {destination}")
    (destination / "weights").mkdir(parents=True)
    shutil.copy2(best, destination / "weights" / "best.pt")
    shutil.copy2(evaluation_path, destination / "evaluation.json")
    copied_ncnn = destination / "best_ncnn_model"
    shutil.copytree(ncnn, copied_ncnn)
    artifact_files = [path for path in destination.rglob("*") if path.is_file()]
    checksums = {
        str(path.relative_to(destination)): sha256_file(path)
        for path in sorted(artifact_files)
    }

    artifacts.append({
        "id": artifact_id,
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "git_commit": dataset_manifest.get_git_commit(),
        "task": "semantic",
        "classes": ["road"],
        "architecture": "yolo26n-sem",
        "dataset": (
            dataset_manifest.rel_path(evaluation["data"])
            if evaluation.get("data") else None
        ),
        "metrics": evaluation.get("sem"),
        "gates": evaluation.get("gates"),
        "artifact_path": dataset_manifest.rel_path(destination),
        "deploy_path": dataset_manifest.rel_path(copied_ncnn),
        "evaluation": dataset_manifest.rel_path(destination / "evaluation.json"),
        "checksums": checksums,
        "selected": True,
    })
    manifest_path.write_text(
        yaml.safe_dump(manifest, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    print(f"registered {artifact_id}: {destination}")


if __name__ == "__main__":
    main()
