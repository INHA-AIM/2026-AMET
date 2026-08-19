"""ROS-independent command limiting for fast local tests."""


def clamp_value(value: float, absolute_limit: float) -> float:
    """Clamp a scalar to a symmetric non-negative limit."""
    if absolute_limit < 0.0:
        raise ValueError("absolute_limit must be non-negative")
    return max(-absolute_limit, min(absolute_limit, value))
