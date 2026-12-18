from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..interfaces.containers import Pose

class BaseController(ABC): 
    """
    Contract for a general output controller. 

    Output controllers are selected in config.py and called sequentially by estimator.py

    All controllers must inherit from this base class. 
    """
    @abstractmethod
    def publish(self, tag_id: int, pose: Pose) -> None:
        """Publishes the results through the controller""" 

    @abstractmethod
    def close(self) -> None:
        """Safely closes the controller"""
