"""Shared interpolation helpers for CRAFT hand demos."""

from __future__ import annotations

from typing import Iterable

import numpy as np


def interp(start: float, end: float, num_steps: int) -> Iterable[float]:
    if num_steps <= 1:
        yield end
        return

    for alpha in np.linspace(0.0, 1.0, num_steps):
        yield float((1.0 - alpha) * start + alpha * end)


def interpolate_ctrl(start: np.ndarray, end: np.ndarray, frames: int) -> Iterable[np.ndarray]:
    if frames <= 1:
        yield end.copy()
        return

    for alpha in np.linspace(0.0, 1.0, frames):
        yield (1.0 - alpha) * start + alpha * end
