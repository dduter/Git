"""Pluggable conveyor vision & scanner inspection package (`fake` | `ros2`)."""

from .conveyor_vision import (
    ConveyorVisionPipeline,
    ConveyorVisionVerdict,
)

__all__ = [
    "ConveyorVisionPipeline",
    "ConveyorVisionVerdict",
]
