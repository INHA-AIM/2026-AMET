"""OpenCV-based AMET perception algorithms."""

from importlib import import_module

__all__ = [
    "FittedSegment",
    "LaneResult",
    "MetricPoint",
    "YellowCenterlineDetector",
]


def __getattr__(name):
    """Load BEV symbols only when a caller first requests one."""
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

    bev_module = import_module(".bev", __name__)
    value = getattr(bev_module, name)
    globals()[name] = value
    return value
