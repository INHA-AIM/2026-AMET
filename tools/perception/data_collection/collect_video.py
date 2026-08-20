import cv2
import numpy as np
import rclpy
import subprocess
import time
import os
import yaml
from datetime import datetime
from pathlib import Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

# ===== 설정 =====
CAMERA_TOPIC = "/camera/image_raw/compressed"
FPS = 15
INIT_WAIT_SEC = 1.0    # 첫 프레임 대기 1회당 타임아웃 (초)
MAX_INIT_RETRIES = 5   # 첫 프레임 수신 실패 시 재시도 횟수

REPO_ROOT = Path(__file__).resolve().parents[3]
MANIFEST_PATH = REPO_ROOT / "datasets" / "manifest.yaml"

# 컨테이너/로봇 쪽에는 팀 공유 폴더(Z:\...)가 마운트돼 있지 않아 로컬(레포 내부)에
# 저장한다. 수집 후에는 Z: 드라이브가 마운트된 PC에서 직접 옮겨야 한다.
OUTPUT_DIR = str(REPO_ROOT / "collected_data")


def decode_compressed_image(msg):
    """CompressedImage 메시지를 OpenCV 이미지(BGR)로 반환. 디코딩 실패 시 None."""
    img_array = np.frombuffer(msg.data, dtype=np.uint8)
    return cv2.imdecode(img_array, cv2.IMREAD_COLOR)


class CameraRecorderNode(Node):
    def __init__(self):
        super().__init__("collect_video")
        self.latest_frame = None
        self.has_new_frame = False
        self.create_subscription(
            CompressedImage, CAMERA_TOPIC, self._on_image, qos_profile_sensor_data
        )

    def _on_image(self, msg):
        frame = decode_compressed_image(msg)
        if frame is None:
            self.get_logger().warn("수신된 데이터를 이미지로 디코딩하지 못했습니다.")
            return
        self.latest_frame = frame
        self.has_new_frame = True

    def take_frame(self):
        """이전 tick 이후 새로 수신된 프레임이 있으면 반환하고 소비 처리, 없으면 None."""
        if not self.has_new_frame:
            return None
        self.has_new_frame = False
        return self.latest_frame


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

    frame_interval = 1.0 / FPS

    rclpy.init()
    node = CameraRecorderNode()

    print(f"{FPS}FPS로 녹화를 시작합니다. 종료하려면 Ctrl+C를 누르세요.")
    print(f"카메라 토픽: {CAMERA_TOPIC}")

    # 첫 프레임 수신 대기 후 VideoWriter 초기화
    first_frame = None
    for attempt in range(1, MAX_INIT_RETRIES + 1):
        rclpy.spin_once(node, timeout_sec=INIT_WAIT_SEC)
        first_frame = node.take_frame()
        if first_frame is not None:
            break
        print(f"카메라 토픽 수신 대기 중, 재시도 {attempt}/{MAX_INIT_RETRIES}...")

    if first_frame is None:
        print("오류: 카메라 토픽에서 프레임을 받지 못했습니다. 토픽 이름과 시뮬레이터 상태를 확인하세요.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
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
            remaining = next_capture_time - time.time()
            rclpy.spin_once(node, timeout_sec=max(remaining, 0.0))
            next_capture_time += frame_interval  # 처리 지연이 누적되지 않도록 절대시각 기준으로 증가

            frame = node.take_frame()

            if frame is None:
                fail_count += 1
                continue

            if frame.shape[:2] != (height, width):
                frame = cv2.resize(frame, (width, height))

            writer.write(frame)
            frame_count += 1

            elapsed = time.time() - start_time
            print(f"\r수집 중... {elapsed:.1f}s | 저장된 프레임 {frame_count} | 누락 {fail_count}", end="")

    except KeyboardInterrupt:
        print()
        print("Ctrl+C 감지, 녹화를 종료합니다...")

    finally:
        writer.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

        actual_duration = time.time() - start_time
        actual_fps = frame_count / actual_duration if actual_duration > 0 else 0
        print("수집 완료.")
        print(f"저장 경로: {output_path}")
        print(f"총 프레임 수: {frame_count}")
        print(f"실제 평균 FPS: {actual_fps:.2f} (목표 {FPS})")
        if fail_count > 0:
            print(f"수집 중 새 프레임이 없었던 tick: {fail_count}회 (영상에서는 직전 프레임 유지 없이 건너뛰어짐)")

        append_manifest_entry({
            "id": dataset_id,
            "created_at": collected_at.isoformat(timespec="seconds"),
            "collector": get_collector(),
            "git_commit": get_git_commit(),
            "source": "ROS 2 topic subscription (tools/perception/data_collection/collect_video.py)",
            "topic": CAMERA_TOPIC,
            "msg_type": "sensor_msgs/msg/CompressedImage",
            "qos": "sensor_data",
            "artifact_path": output_path,
            "target_fps": FPS,
            "actual_fps": round(actual_fps, 2),
            "frame_count": frame_count,
            "duration_seconds": round(actual_duration, 1),
            "missed_ticks": fail_count,
            "scenario": "TODO: 시나리오/맵 정보를 채워주세요",
            "environment": "TODO: 환경 조건을 채워주세요",
        })


if __name__ == "__main__":
    collect_video()
