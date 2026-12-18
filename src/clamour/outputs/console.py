from __future__ import annotations

from typing import TYPE_CHECKING

from .base_controller import BaseController
from ..custom_terminal import print

if TYPE_CHECKING:
    from ..interfaces.containers import Pose

class ConsoleController(BaseController): 

    def publish(self, tag_id: int, pose: Pose) -> None:
        print(f"Pose estimated (m): x: {pose.x:.3f}, y: {pose.y:.3f}, z: {pose.z:.3f}, yaw: {pose.heading:.1f}", 'info', 'loc')
    
    def close(self) -> None:
        pass 