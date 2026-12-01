from viz.exporter import FrameRecorder
from viz.renderer import SwarmRenderer

__all__ = ["SwarmRenderer", "FrameRecorder", "SwarmApp", "main"]


def __getattr__(name: str):
    if name in ("SwarmApp", "main"):
        from viz import app

        return getattr(app, name)
    raise AttributeError(f"module 'viz' has no attribute {name!r}")
