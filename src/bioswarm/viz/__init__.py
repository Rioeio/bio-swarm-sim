from bioswarm.viz.exporter import FrameRecorder
from bioswarm.viz.renderer import SwarmRenderer

__all__ = ["SwarmRenderer", "FrameRecorder", "SwarmApp", "main"]


def __getattr__(name: str):
    if name in ("SwarmApp", "main"):
        from bioswarm.viz import app

        return getattr(app, name)
    raise AttributeError(f"module 'viz' has no attribute {name!r}")
