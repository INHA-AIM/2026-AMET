"""ROS-independent planning calculations for fast local tests."""


def calculate_motion(
    *,
    valid: bool,
    enabled: bool,
    lateral_error: float,
    heading_error: float,
    target_speed: float,
    lateral_gain: float,
    heading_gain: float,
) -> tuple[float, float]:
    """Return speed and steering, or a stop command when motion is unsafe."""
    if not enabled or not valid:
        return 0.0, 0.0
    steering = -(
        lateral_gain * lateral_error + heading_gain * heading_error
    )
    return target_speed, steering
