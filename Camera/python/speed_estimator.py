"""Tracking-based image-plane velocity estimation (pixels/second).

This is not a physical ground-plane speed measurement. A calibration and a
camera-to-road projection are required before showing real-world km/h.
"""
from __future__ import annotations

import math


class PixelSpeedEstimator:
    def __init__(self, smoothing: float = 0.35, max_gap_s: float = 2.0):
        self.smoothing = float(smoothing)
        self.max_gap_s = float(max_gap_s)
        self._state = {}

    def update(self, track_id: int, x_px: float, y_px: float, time_s: float):
        """Return smoothed speed (px/s) or None until a valid second sample."""
        previous = self._state.get(track_id)
        speed = None
        if previous is not None:
            old_x, old_y, old_time, old_speed = previous
            dt = time_s - old_time
            if 0.05 <= dt <= self.max_gap_s:
                current = math.hypot(x_px - old_x, y_px - old_y) / dt
                speed = (current if old_speed is None else
                         old_speed * (1 - self.smoothing) + current * self.smoothing)
        self._state[track_id] = (x_px, y_px, time_s, speed)
        return speed

    def prune(self, now_s: float, age_s: float = 3.0) -> None:
        self._state = {key: state for key, state in self._state.items()
                       if 0.0 <= now_s - state[2] <= age_s}

    def reset(self) -> None:
        self._state.clear()
