"""datasets/manifest.yaml에 수집본 메타데이터를 기록하는 공용 헬퍼 (collect_video.py, collect_frames.py 공용)."""

import subprocess
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
MANIFEST_PATH = REPO_ROOT / "datasets" / "manifest.yaml"


def git_output(*args):
    try:
        result = subprocess.run(
            ["git", "-C", str(REPO_ROOT), *args],
            capture_output=True, text=True, timeout=5, check=True,
        )
        return result.stdout.strip()
    except Exception:
        return ""


def get_git_commit():
    return git_output("rev-parse", "HEAD") or "unknown"


def get_collector():
    name = git_output("config", "user.name")
    email = git_output("config", "user.email")
    if name or email:
        return f"{name} <{email}>".strip()
    return "unknown"


def append_entry(entry):
    """docs/perception-workflow.md의 데이터 수집 컨벤션에 따라 manifest에 수집본 1건을 추가한다."""
    try:
        if MANIFEST_PATH.exists():
            with open(MANIFEST_PATH, "r", encoding="utf-8") as f:
                manifest = yaml.safe_load(f) or {}
        else:
            manifest = {}

        manifest.setdefault("schema_version", 1)
        manifest.setdefault("datasets", [])
        manifest["datasets"].append(entry)

        with open(MANIFEST_PATH, "w", encoding="utf-8") as f:
            yaml.safe_dump(manifest, f, allow_unicode=True, sort_keys=False)

        print(f"datasets/manifest.yaml에 수집본을 등록했습니다 (id: {entry['id']}).")
    except Exception as e:
        print(f"경고: manifest.yaml 등록 실패 - {e}")
        print("수동으로 datasets/manifest.yaml에 이번 수집본을 기록해주세요.")
