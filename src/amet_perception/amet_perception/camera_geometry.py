"""카메라 pan/tilt 축의 목표·관측·부호 판별 로직 (ROS 비의존).

부호 문제
---------
``/camera/tilt`` 로 보내는 명령값의 부호와 ``/joint_states`` 가 보고하는 joint 값의 부호가
서로 다를 수 있고, 참고할 수 있는 세 출처가 서로 어긋난다.

* PhysiCar ROS 레퍼런스: ``/camera/tilt`` 는 "+ 가 위쪽"
* URDF ``camera_tilt_joint`` 축 ``0 1 0`` → 우수법상 + 가 아래쪽
* 시뮬 SDF 의 같은 joint 축 ``0 -1 0`` → URDF 와 반대

그래서 가정하지 않고 **첫 지령 후 관측값으로 판별**한다. ``joint = sign * command`` 의
``sign`` 을 ``+1`` 인지 ``-1`` 인지만 알아내면 이후 이탈 감지가 성립한다.
"""

import math

#: 부호가 아직 확정되지 않은 상태.
SIGN_UNKNOWN = 0.0

#: 드라이버에 하드코딩된 서보 한계 (physicar_bringup/config/driver_params.yaml 주석).
MAX_ANGLE_DEG = 30.0


def command_for_down_deg(down_deg):
    """아래로 ``down_deg`` 만큼 숙이기 위해 ``/camera/tilt`` 에 보낼 값(rad).

    토픽 규약이 "+ 가 위쪽"이므로 아래 방향은 음수다. pan 도 "+ 가 왼쪽"이라
    오른쪽 목표에 같은 함수를 쓴다.
    """
    if abs(down_deg) > MAX_ANGLE_DEG:
        raise ValueError(
            f"{down_deg}deg 는 서보 한계 +-{MAX_ANGLE_DEG}deg 를 벗어난다."
        )
    return -math.radians(down_deg)


class Axis:
    """pan 또는 tilt 한 축의 상태."""

    def __init__(self, name, joint_name, target_rad, sign=SIGN_UNKNOWN):
        if sign not in (SIGN_UNKNOWN, 1.0, -1.0):
            raise ValueError(f"sign 은 0.0 / +1.0 / -1.0 중 하나여야 한다: {sign}")
        self.name = name
        self.joint_name = joint_name
        self.target_rad = float(target_rad)
        self.sign = float(sign)
        self.observed = None

    @property
    def command(self):
        """토픽으로 내보낼 명령값."""
        return self.target_rad

    def expected_joint(self):
        """부호가 확정됐을 때 ``/joint_states`` 에서 기대되는 값. 아니면 ``None``."""
        if self.sign == SIGN_UNKNOWN:
            return None
        return self.sign * self.target_rad

    def resolve_sign(self, observed, tolerance_rad):
        """관측값으로 부호를 확정한다.

        Returns:
            확정된 부호(``+1.0``/``-1.0``). 이번 호출로 확정되지 않았으면 ``None``.
        """
        if self.sign != SIGN_UNKNOWN:
            return None
        if abs(self.target_rad) <= tolerance_rad:
            # 목표가 0 근처면 두 부호가 구분되지 않는다.
            return None
        if abs(observed - self.target_rad) <= tolerance_rad:
            self.sign = 1.0
        elif abs(observed + self.target_rad) <= tolerance_rad:
            self.sign = -1.0
        else:
            return None
        return self.sign

    def update(self, observed, tolerance_rad):
        """관측값을 반영하고, 이번에 부호가 확정됐으면 그 값을 돌려준다."""
        self.observed = float(observed)
        return self.resolve_sign(self.observed, tolerance_rad)

    def aligned(self, tolerance_rad):
        """관측 각도가 목표에 들어와 있는가."""
        if self.observed is None:
            return False
        if abs(self.target_rad) <= tolerance_rad:
            # 목표가 0 근처면 부호를 판별할 수 없다(양쪽 부호가 같은 값을 준다).
            # 이 경우 부호는 애초에 의미가 없으므로 관측값이 0 근처인지만 본다.
            # 이걸 빼먹으면 pan 목표가 0 일 때 sign 이 영원히 미확정으로 남아
            # aligned() 가 항상 False 가 되고, locked 이 절대 서지 않는다.
            return abs(self.observed) <= tolerance_rad
        expected = self.expected_joint()
        if expected is None:
            return False
        return abs(self.observed - expected) <= tolerance_rad

    def describe(self):
        """로그용 한 줄 설명."""
        if self.observed is None:
            return f"{self.name}: joint 미수신"
        if abs(self.target_rad) <= 1e-6:
            return f"{self.name}: 관측 {math.degrees(self.observed):+.2f}deg 목표 0.00deg"
        expected = self.expected_joint()
        if expected is None:
            return f"{self.name}: 부호 미확정 (관측 {math.degrees(self.observed):+.2f}deg)"
        return (
            f"{self.name}: 관측 {math.degrees(self.observed):+.2f}deg "
            f"목표 {math.degrees(expected):+.2f}deg"
        )
