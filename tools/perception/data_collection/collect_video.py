import cv2
import numpy as np
import requests
import subprocess
import time
import os
import yaml
from datetime import datetime
from pathlib import Path

# ===== 설정 =====
ROBOT_URL = "http://127.0.0.1:8000/camera"
OUTPUT_DIR = r"Z:\AIM_2026\대회\2026 자율주행 해커톤 경진대회 (AMET)"
FPS = 15
TIMEOUT = 2.0          # 요청 타임아웃 (초)
MAX_INIT_RETRIES = 5   # 첫 프레임 수신 실패 시 재시도 횟수

REPO_ROOT = Path(__file__).resolve().parents[3]
MANIFEST_PATH = REPO_ROOT / "datasets" / "manifest.yaml"


def fetch_frame(session, url, timeout=TIMEOUT):
    """카메라 서버에서 프레임 1장을 받아 OpenCV 이미지(BGR)로 반환. 실패 시 None."""
    try:
        resp = session.get(url, timeout=timeout)
        resp.raise_for_status()
        img_array = np.frombuffer(resp.content, dtype=np.uint8)
        frame = cv2.imdecode(img_array, cv2.IMREAD_COLOR)
        if frame is None:
            print("경고: 수신된 데이터를 이미지로 디코딩하지 못했습니다.")
        return frame
    except requests.exceptions.RequestException as e:
        print(f"경고: 요청 실패 - {e}")
        return None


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


def append_manifest_entry(entry):
    """datasets/manifest.yaml에 이번 수집본 메타데이터를 추가한다 (팀 컨벤션: docs/perception-workflow.md 참고)."""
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


def collect_video():
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    collected_at = datetime.now()
    timestamp = collected_at.strftime("%Y%m%d_%H%M%S")
    dataset_id = f"video-{timestamp}"
    output_filename = f"collected_video_{timestamp}.mp4"
    output_path = os.path.join(OUTPUT_DIR, output_filename)

    session = requests.Session()
    frame_interval = 1.0 / FPS

    print(f"{FPS}FPS로 녹화를 시작합니다. 종료하려면 Ctrl+C를 누르세요.")
    print(f"카메라 URL: {ROBOT_URL}")

    # 첫 프레임으로 해상도 확인 후 VideoWriter 초기화
    first_frame = None
    for attempt in range(1, MAX_INIT_RETRIES + 1):
        first_frame = fetch_frame(session, ROBOT_URL)
        if first_frame is not None:
            break
        print(f"카메라 서버 응답 없음, 재시도 {attempt}/{MAX_INIT_RETRIES}...")
        time.sleep(0.5)

    if first_frame is None:
        print("오류: 카메라 서버에 연결할 수 없습니다. ROBOT_URL과 시뮬레이터 상태를 확인하세요.")
        return

    height, width = first_frame.shape[:2]
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(output_path, fourcc, FPS, (width, height))
    writer.write(first_frame)

    frame_count = 1
    fail_count = 0
    start_time = time.time()
    next_capture_time = start_time + frame_interval

    try:
        while True:
            now = time.time()
            if now < next_capture_time:
                time.sleep(next_capture_time - now)

            frame = fetch_frame(session, ROBOT_URL)
            next_capture_time += frame_interval  # 요청 지연이 누적되지 않도록 절대시각 기준으로 증가

            if frame is None:
                fail_count += 1
                continue

            if frame.shape[:2] != (height, width):
                frame = cv2.resize(frame, (width, height))

            writer.write(frame)
            frame_count += 1

            elapsed = time.time() - start_time
            print(f"\r수집 중... {elapsed:.1f}s | 저장된 프레임 {frame_count} | 실패 {fail_count}", end="")

    except KeyboardInterrupt:
        print()
        print("Ctrl+C 감지, 녹화를 종료합니다...")

    finally:
        writer.release()
        session.close()

        actual_duration = time.time() - start_time
        actual_fps = frame_count / actual_duration if actual_duration > 0 else 0
        print("수집 완료.")
        print(f"저장 경로: {output_path}")
        print(f"총 프레임 수: {frame_count}")
        print(f"실제 평균 FPS: {actual_fps:.2f} (목표 {FPS})")
        if fail_count > 0:
            print(f"수집 중 실패한 요청: {fail_count}회 (영상에서는 건너뛰어짐)")

        append_manifest_entry({
            "id": dataset_id,
            "created_at": collected_at.isoformat(timespec="seconds"),
            "collector": get_collector(),
            "git_commit": get_git_commit(),
            "source": "camera REST API poll (tools/perception/data_collection/collect_video.py)",
            "artifact_path": output_path,
            "target_fps": FPS,
            "actual_fps": round(actual_fps, 2),
            "frame_count": frame_count,
            "duration_seconds": round(actual_duration, 1),
            "failed_requests": fail_count,
            "scenario": "TODO: 시나리오/맵 정보를 채워주세요",
            "environment": "TODO: 환경 조건을 채워주세요",
        })


if __name__ == "__main__":
    collect_video()
