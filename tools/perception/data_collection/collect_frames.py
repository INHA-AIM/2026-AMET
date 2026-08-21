import cv2
import numpy as np
import rclpy
import time
import os
from datetime import datetime
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

import dataset_manifest

# ===== 설정 =====
CAMERA_TOPIC = "/camera/image_raw/compressed"
FPS = 15
INIT_WAIT_SEC = 1.0    # 첫 프레임 대기 1회당 타임아웃 (초)
MAX_INIT_RETRIES = 5   # 첫 프레임 수신 실패 시 재시도 횟수

# 컨테이너/로봇 쪽에는 팀 공유 폴더(Z:\...)가 마운트돼 있지 않아 레포 안 data/ 에
# 저장한다(.gitignore 제외 대상, 규칙은 data/README.md). 수집 후 로컬 PC 로 옮긴다.
OUTPUT_DIR = str(dataset_manifest.CAPTURES_DIR)


def guess_extension(msg_format):
    """CompressedImage.format 문자열(예: 'jpeg', 'bgr8; jpeg compressed bgr8')에서 확장자를 추정."""
    fmt = (msg_format or "").lower()
    if "png" in fmt:
        return "png"
    return "jpg"


def is_decodable(data):
    img_array = np.frombuffer(data, dtype=np.uint8)
    return cv2.imdecode(img_array, cv2.IMREAD_COLOR) is not None


class FrameRecorderNode(Node):
    def __init__(self):
        super().__init__("collect_frames")
        self.latest_msg = None
        self.has_new_frame = False
        self.create_subscription(
            CompressedImage, CAMERA_TOPIC, self._on_image, qos_profile_sensor_data
        )

    def _on_image(self, msg):
        if not is_decodable(msg.data):
            self.get_logger().warn("수신된 데이터를 이미지로 디코딩하지 못했습니다.")
            return
        self.latest_msg = msg
        self.has_new_frame = True

    def take_frame(self):
        """이전 tick 이후 새로 수신된 프레임이 있으면 반환하고 소비 처리, 없으면 None."""
        if not self.has_new_frame:
            return None
        self.has_new_frame = False
        return self.latest_msg


def collect_frames():
    collected_at = datetime.now()
    timestamp = collected_at.strftime("%Y%m%d_%H%M%S")
    dataset_id = f"frames-{timestamp}"
    session_dir = os.path.join(OUTPUT_DIR, "frames", f"collected_frames_{timestamp}")
    os.makedirs(session_dir, exist_ok=True)

    frame_interval = 1.0 / FPS

    rclpy.init()
    node = FrameRecorderNode()

    print(f"{FPS}FPS로 프레임 저장을 시작합니다. 종료하려면 Ctrl+C를 누르세요.")
    print(f"카메라 토픽: {CAMERA_TOPIC}")

    # 첫 프레임 수신 대기
    first_msg = None
    for attempt in range(1, MAX_INIT_RETRIES + 1):
        rclpy.spin_once(node, timeout_sec=INIT_WAIT_SEC)
        first_msg = node.take_frame()
        if first_msg is not None:
            break
        print(f"카메라 토픽 수신 대기 중, 재시도 {attempt}/{MAX_INIT_RETRIES}...")

    if first_msg is None:
        print("오류: 카메라 토픽에서 프레임을 받지 못했습니다. 토픽 이름과 시뮬레이터 상태를 확인하세요.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return

    extension = guess_extension(first_msg.format)

    def save_frame(msg, index):
        frame_path = os.path.join(session_dir, f"frame_{index:06d}.{extension}")
        with open(frame_path, "wb") as f:
            f.write(bytes(msg.data))

    save_frame(first_msg, 1)
    frame_count = 1
    fail_count = 0
    start_time = time.time()
    next_capture_time = start_time + frame_interval

    try:
        while True:
            remaining = next_capture_time - time.time()
            rclpy.spin_once(node, timeout_sec=max(remaining, 0.0))
            next_capture_time += frame_interval  # 처리 지연이 누적되지 않도록 절대시각 기준으로 증가

            msg = node.take_frame()

            if msg is None:
                fail_count += 1
                continue

            frame_count += 1
            save_frame(msg, frame_count)

            elapsed = time.time() - start_time
            print(f"\r수집 중... {elapsed:.1f}s | 저장된 프레임 {frame_count} | 누락 {fail_count}", end="")

    except KeyboardInterrupt:
        print()
        print("Ctrl+C 감지, 수집을 종료합니다...")

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

        actual_duration = time.time() - start_time
        actual_fps = frame_count / actual_duration if actual_duration > 0 else 0
        print("수집 완료.")
        print(f"저장 경로: {session_dir}")
        print(f"총 프레임 수: {frame_count}")
        print(f"실제 평균 FPS: {actual_fps:.2f} (목표 {FPS})")
        if fail_count > 0:
            print(f"수집 중 새 프레임이 없었던 tick: {fail_count}회 (건너뛰어짐)")

        dataset_manifest.append_entry({
            "id": dataset_id,
            "created_at": collected_at.isoformat(timespec="seconds"),
            "collector": dataset_manifest.get_collector(),
            "git_commit": dataset_manifest.get_git_commit(),
            "source": "ROS 2 topic subscription, raw frame dump, no re-encoding (tools/perception/data_collection/collect_frames.py)",
            "topic": CAMERA_TOPIC,
            "msg_type": "sensor_msgs/msg/CompressedImage",
            "qos": "sensor_data",
            "artifact_path": session_dir,
            "image_format": extension,
            "target_fps": FPS,
            "actual_fps": round(actual_fps, 2),
            "frame_count": frame_count,
            "duration_seconds": round(actual_duration, 1),
            "missed_ticks": fail_count,
            "scenario": "TODO: 시나리오/맵 정보를 채워주세요",
            "environment": "TODO: 환경 조건을 채워주세요",
        })


if __name__ == "__main__":
    collect_frames()
