from __future__ import annotations

import socket
import struct
from typing import TYPE_CHECKING

from .base_controller import BaseController

if TYPE_CHECKING:
    from ..interfaces.containers import Pose

UDP_HOST = "127.0.0.1" # host and port need to match dynamic_MIST
UDP_PORT = 5005

class DynamicController(BaseController): 
    def __init__(self): 
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock_dest = (UDP_HOST, UDP_PORT) 

    def publish(self, tag_id: int, pose: Pose) -> None:
        packet = struct.pack("<ifff", tag_id, *pose.coordinates)
        self._socket.sendto(packet, self.sock_dest)

    def close(self) -> None:
        self._socket.close()
    