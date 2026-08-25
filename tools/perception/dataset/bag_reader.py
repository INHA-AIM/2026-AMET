"""ROS 2 설치 없이도 rosbag2 를 읽는다.

    from bag_reader import open_bag

    with open_bag(path) as bag:
        print(bag.types)                       # {토픽: 메시지타입}
        for topic, msg, stamp_ns in bag.messages(["/camera/image_raw/compressed"]):
            ...

왜 필요한가
------------
라벨 생성·필터·검사는 전부 bag 에서 나온다. 그런데 학습 PC 에는 ROS 2 가 없다(시뮬과 ROS 는
Codespaces 쪽이고 학습 PC 는 GPU 머신이다). 그래서 라벨을 고칠 때마다 Codespaces 를 거쳐야
했고, ``/scan_filtered`` 같은 토픽은 내보내기에 아예 없어서 로컬에서 볼 방법이 없었다.

``rosbags`` (pip, 순수 파이썬)는 mcap·sqlite3 두 저장 형식을 모두 읽고 우리가 쓰는 표준
메시지 타입을 전부 안다. ROS 컨테이너(2~4 GB)를 띄울 필요가 없다.

백엔드 선택
-----------
``rosbag2_py`` 가 import 되면 그걸 쓰고(Codespaces), 없으면 ``rosbags`` 로 넘어간다(로컬).
``AMET_BAG_BACKEND=rosbags`` 로 강제할 수 있다 — 두 백엔드가 같은 결과를 내는지 확인할 때 쓴다.

두 백엔드의 차이를 여기서 흡수한다
----------------------------------
* ``rosbags`` 는 ``uint8[]`` 필드를 numpy 배열로 준다. ``CompressedImage.data`` 를
  ``bytes`` 로 맞춰 준다 — 그대로 파일에 쓰면 numpy repr 이 아니라 원본 JPEG 이어야 한다.
* 시각은 양쪽 모두 **bag 이 기록한 수신 시각(ns)** 을 쓴다. ``header.stamp`` 를 섞으면
  토픽마다 다른 시계를 비교하게 된다 (``generate_labels.read_bag_messages`` 주석 참고).
"""

import contextlib
import os

#: ``uint8[]`` 를 bytes 로 되돌려야 하는 필드. (메시지타입, 필드명)
_BYTES_FIELDS = {
    ("sensor_msgs/msg/CompressedImage", "data"),
    ("sensor_msgs/msg/Image", "data"),
}


def _normalize(msgtype, msg):
    """백엔드 간 표현 차이를 흡수한다. 원본 객체를 그대로 돌려주는 것이 기본이다."""
    for mtype, field in _BYTES_FIELDS:
        if msgtype == mtype:
            value = getattr(msg, field, None)
            if value is not None and not isinstance(value, (bytes, bytearray)):
                # numpy uint8 배열 -> bytes. tobytes() 가 없으면 bytes() 로 떨어진다.
                object.__setattr__(msg, field,
                                   value.tobytes() if hasattr(value, "tobytes") else bytes(value))
    return msg


class _Rosbag2PyHandle:
    """ROS 2 가 설치된 환경(Codespaces)용."""

    def __init__(self, path):
        import rosbag2_py

        self._rosbag2_py = rosbag2_py
        self._path = str(path)
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=self._path, storage_id=""),
            rosbag2_py.ConverterOptions("", ""),
        )
        self.types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        self._reader = reader

    def messages(self, topics=None):
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        wanted = set(topics) if topics else None
        # SequentialReader 는 한 번만 순회할 수 있다. messages() 를 두 번 부르면
        # 두 번째가 조용히 비므로 매번 새로 연다.
        reader = self._rosbag2_py.SequentialReader()
        reader.open(
            self._rosbag2_py.StorageOptions(uri=self._path, storage_id=""),
            self._rosbag2_py.ConverterOptions("", ""),
        )
        while reader.has_next():
            topic, data, stamp_ns = reader.read_next()
            if wanted is not None and topic not in wanted:
                continue
            msgtype = self.types[topic]
            msg = deserialize_message(data, get_message(msgtype))
            yield topic, _normalize(msgtype, msg), stamp_ns

    def close(self):
        self._reader = None


class _RosbagsHandle:
    """ROS 2 가 없는 환경(학습 PC)용. pip 의 ``rosbags`` 만 있으면 된다."""

    def __init__(self, path):
        from rosbags.highlevel import AnyReader
        from pathlib import Path

        self._reader = AnyReader([Path(path)])
        self._reader.open()
        self.types = {c.topic: c.msgtype for c in self._reader.connections}

    def messages(self, topics=None):
        wanted = set(topics) if topics else None
        conns = [c for c in self._reader.connections
                 if wanted is None or c.topic in wanted]
        # rosbags 는 connections=[] 를 "전부" 로 해석한다. 없는 토픽을 물어보면
        # 빈 결과가 아니라 bag 전체가 돌아오고, 부르는 쪽은 그걸 그 토픽으로 믿는다.
        # rosbag2_py 백엔드는 조용히 빈 결과를 주므로 여기서 맞춰 둔다.
        if wanted is not None and not conns:
            return
        for conn, stamp_ns, raw in self._reader.messages(connections=conns):
            msg = self._reader.deserialize(raw, conn.msgtype)
            yield conn.topic, _normalize(conn.msgtype, msg), stamp_ns

    def close(self):
        self._reader.close()


def pick_backend():
    """쓸 백엔드 이름을 정한다. 실제 import 는 핸들 생성 시점에 한다."""
    forced = os.environ.get("AMET_BAG_BACKEND")
    if forced:
        if forced not in ("rosbag2_py", "rosbags"):
            raise SystemExit(
                f"AMET_BAG_BACKEND 는 'rosbag2_py' 또는 'rosbags' 여야 한다: {forced!r}")
        return forced
    try:
        import rosbag2_py  # noqa: F401
        import rclpy.serialization  # noqa: F401
    except ImportError:
        return "rosbags"
    return "rosbag2_py"


@contextlib.contextmanager
def open_bag(path, backend=None):
    """bag 을 열고 ``.types`` 와 ``.messages()`` 를 가진 핸들을 준다.

    Args:
        path: bag 디렉터리(또는 파일) 경로.
        backend: ``None`` 이면 자동 선택. 테스트에서 고정할 때만 지정한다.
    """
    name = backend or pick_backend()
    klass = _RosbagsHandle if name == "rosbags" else _Rosbag2PyHandle
    try:
        handle = klass(path)
    except ImportError as exc:
        raise SystemExit(
            f"bag 을 읽을 수 없다 ({name} 백엔드): {exc}\n"
            "ROS 2 가 없는 환경이면  pip install rosbags  로 해결된다."
        ) from exc
    handle.backend = name
    try:
        yield handle
    finally:
        handle.close()
