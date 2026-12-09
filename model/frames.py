"""Frame conversions, amplitude invariant, matching Tandem-Sim docs/spec.md.

Three phase to two phase keeps the amplitude, so a current of 1 A on the alpha
axis is 1 A in phase A, not 1.5 A. The Park transform uses
iq = -i_alpha sin + i_beta cos, which is the convention the twin uses and the
one the parameter set was derived with. A sign error here would make the torque
negative and the loop would drive the shaft the wrong way, so every function in
this file is tested against the phase plant rather than trusted.

Standard library only, like the rest of the model.
"""

from __future__ import annotations

import math

SQRT3_OVER_2 = math.sqrt(3.0) / 2.0


def clarke(a: float, b: float, c: float) -> tuple[float, float]:
    return (2.0 / 3.0) * (a - 0.5 * b - 0.5 * c), (2.0 / 3.0) * SQRT3_OVER_2 * (b - c)


def inverse_clarke(alpha: float, beta: float) -> tuple[float, float, float]:
    return alpha, -0.5 * alpha + SQRT3_OVER_2 * beta, -0.5 * alpha - SQRT3_OVER_2 * beta


def park(alpha: float, beta: float, theta_e: float) -> tuple[float, float]:
    cos = math.cos(theta_e)
    sin = math.sin(theta_e)
    return alpha * cos + beta * sin, -alpha * sin + beta * cos


def inverse_park(d: float, q: float, theta_e: float) -> tuple[float, float]:
    cos = math.cos(theta_e)
    sin = math.sin(theta_e)
    return d * cos - q * sin, d * sin + q * cos


def limit_vector(d: float, q: float, magnitude: float) -> tuple[float, float]:
    """Scale a dq vector down to a circle. The inverter can only reach so far.

    Limiting each axis on its own would allow a vector of sqrt(2) times the
    limit on the diagonal, which is the classic way to ask a bridge for a
    voltage it does not have.
    """
    norm = math.hypot(d, q)
    if norm <= magnitude or norm == 0.0:
        return d, q
    scale = magnitude / norm
    return d * scale, q * scale
