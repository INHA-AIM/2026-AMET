"""수집본 메타데이터를 data/manifest.yaml 에 기록하는 공용 헬퍼.

데이터 **실체**는 Git 에 넣지 않고 레포 안 ``data/`` 아래에 모은다(규칙: data/README.md).
추적하는 것은 이 매니페스트(목록)뿐이다. 경로는 항상 **레포 상대경로**로 기록한다 —
절대경로로 남기면 사람마다 홈 디렉터리가 달라 목록이 무의미해진다.
"""

import subprocess
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
MANIFEST_PATH = REPO_ROOT / "data" / "manifest.yaml"

# 데이터 실체의 단일 루트. 하위 역할은 data/README.md 에 정리돼 있다.
DATA_ROOT = REPO_ROOT / "data"
SESSIONS_DIR = DATA_ROOT / "sessions"    # 녹화 원본(bag) + 세션별 자동 라벨
CAPTURES_DIR = DATA_ROOT / "captures"    # collect_video.py / collect_frames.py 산출
TRAINING_DIR = DATA_ROOT / "training"    # 학습용으로 합치고 필터링한 세트
EXPORTS_DIR = DATA_ROOT / "exports"      # 로컬 PC 로 내보낼 압축 파일
FIXTURES_DIR = DATA_ROOT / "fixtures"    # 커밋되는 작은 테스트 입력 (실체 아님)


def rel_path(path):
    """레포 안 경로면 레포 상대경로로, 밖이면 절대경로 문자열로 돌려준다."""
    resolved = Path(path).expanduser().resolve()
    try:
        return str(resolved.relative_to(REPO_ROOT))
    except ValueError:
        return str(resolved)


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
    """같은 id는 최신 산출물로 교체하고, 새 id는 목록 끝에 추가한다."""
    try:
        if MANIFEST_PATH.exists():
            with open(MANIFEST_PATH, "r", encoding="utf-8") as f:
                manifest = yaml.safe_load(f) or {}
        else:
            manifest = {}

        manifest.setdefault("schema_version", 1)
        datasets = manifest.setdefault("datasets", [])
        matches = [
            index for index, current in enumerate(datasets)
            if current.get("id") == entry["id"]
        ]
        if matches:
            datasets[matches[0]] = entry
            for index in reversed(matches[1:]):
                del datasets[index]
        else:
            datasets.append(entry)

        with open(MANIFEST_PATH, "w", encoding="utf-8") as f:
            yaml.safe_dump(manifest, f, allow_unicode=True, sort_keys=False)

        print(f"data/manifest.yaml에 수집본을 등록했습니다 (id: {entry['id']}).")
        # 이 파일은 Git 추적 대상이다. 커밋하지 않으면 다음 git pull --rebase 가 막힌다.
        print("  → 목록 공유를 위해 바로 커밋해 주세요: "
              "git add data/manifest.yaml && git commit -m 'data: 수집본 등록' && git push")
    except Exception as e:
        print(f"경고: manifest.yaml 등록 실패 - {e}")
        print("수동으로 data/manifest.yaml에 이번 수집본을 기록해주세요.")
