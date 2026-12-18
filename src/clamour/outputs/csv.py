from __future__ import annotations

import csv
import time
from pathlib import Path
from typing import TYPE_CHECKING

from .base_controller import BaseController
from ..config import FG_SMOOTHER_LAG_S

if TYPE_CHECKING:
    from ..interfaces.containers import Pose

# If no stop or large FG smoothing window, at most save data every 30min 
MAX_CSV_BUFFER_TIME = 30 * 60.0

class CSVController(BaseController):
    """Buffer pose estimates and periodically write them to a CSV file."""

    def __init__(self, output_path: str | Path = "pose_estimation.csv"):
        self.output_path = Path(output_path)
        self._buffer: list[dict[str, object]] = []
        self._last_save_monotonic_ns = time.monotonic_ns()
        self._save_interval_s = min(FG_SMOOTHER_LAG_S, MAX_CSV_BUFFER_TIME)

    def publish(self, tag_id: int, pose: Pose) -> None:
        # TODO: When factor-graph smoothing is available at save time, replace buffered
        # estimates with the latest smoothed estimates for each state instead.
        covariance = "" if pose.covar is None else pose.covar.tolist()
        self._buffer.append({
            "tag_id": tag_id,
            "timestamp_ns": time.time_ns(),
            "x": pose.x,
            "y": pose.y,
            "z": pose.z,
            "heading": pose.heading,
            "roll": pose.roll,
            "pitch": pose.pitch,
            "covariance": covariance,
        })

        elapsed_s = (time.monotonic_ns() - self._last_save_monotonic_ns) / 1_000_000_000
        if elapsed_s >= self._save_interval_s:
            self._save()

    def _save(self) -> None:
        if not self._buffer:
            return

        is_new_file = not self.output_path.exists()
        fieldnames = [
            "tag_id", "timestamp_ns", "x", "y", "z",
            "heading", "roll", "pitch", "covariance",
        ]

        with self.output_path.open("a", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
            if is_new_file:
                writer.writeheader()
            writer.writerows(self._buffer)
            csv_file.flush()

        self._buffer.clear()
        self._last_save_monotonic_ns = time.monotonic_ns()

    def close(self) -> None:
        self._save()

