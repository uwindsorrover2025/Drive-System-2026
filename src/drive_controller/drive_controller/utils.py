"""Utility functions for drive controller.

Provides common math helpers used by the drive controller node for
signal conditioning and differential-drive mixing.
"""

from __future__ import annotations

from typing import Tuple


def clamp(value: float, min_val: float, max_val: float) -> float:
    """Clamp *value* to the closed interval [*min_val*, *max_val*].

    Parameters
    ----------
    value:
        The input value.
    min_val:
        Lower bound.
    max_val:
        Upper bound.

    Returns
    -------
    float
        Clamped value.
    """
    return min_val if value < min_val else max_val if value > max_val else value


def apply_deadband(value: float, deadband: float) -> float:
    """Return 0.0 if *value* is within the deadband, otherwise return *value*.

    Parameters
    ----------
    value:
        Input signal (typically -1.0 to 1.0).
    deadband:
        Threshold below which the value is treated as zero.

    Returns
    -------
    float
        Zero if ``abs(value) < deadband``, otherwise *value*.
    """
    if abs(value) < deadband:
        return 0.0
    return value


def differential_mix(linear: float, angular: float) -> Tuple[float, float]:
    """Arcade-style differential mixing.

    Converts linear (forward/backward) and angular (turn) commands into
    left and right wheel duty cycles.

    Parameters
    ----------
    linear:
        Normalised forward/backward command (-1.0 to 1.0).
    angular:
        Normalised turn command (-1.0 to 1.0).

    Returns
    -------
    tuple[float, float]
        ``(left, right)`` duty cycle pair.
    """
    left = linear - angular
    right = linear + angular
    return left, right


def normalize_mix(left: float, right: float) -> Tuple[float, float]:
    """Proportionally normalise a left/right pair so neither exceeds ±1.0.

    If both values are within [-1.0, 1.0], they are returned unchanged.
    Otherwise both are divided by the larger absolute value, preserving
    the steering ratio.

    Parameters
    ----------
    left:
        Left wheel command.
    right:
        Right wheel command.

    Returns
    -------
    tuple[float, float]
        Normalised ``(left, right)`` pair.
    """
    max_mag = max(abs(left), abs(right), 1.0)
    return left / max_mag, right / max_mag
