"""Rotations and rigid transforms."""

import numpy as np

from armkit.model import Array


def skew(v: Array) -> Array:
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def rotation(axis: Array, angle: float) -> Array:
    """Rodrigues' formula for a unit axis."""
    k = skew(axis)
    return np.asarray(np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k))


def screw_exp(axis: Array, point: Array, angle: float) -> Array:
    """Transform for a rotation by `angle` about the line through `point` along `axis`.

    This is exp([S] angle) for the screw S = (axis, -axis x point).
    """
    t = np.eye(4)
    r = rotation(axis, angle)
    t[:3, :3] = r
    t[:3, 3] = point - r @ point
    return t


def cross(a: Array, b: Array) -> Array:
    """np.cross for vectors (or rows of vectors), without its overhead."""
    out = np.empty(np.broadcast_shapes(a.shape, b.shape))
    out[..., 0] = a[..., 1] * b[..., 2] - a[..., 2] * b[..., 1]
    out[..., 1] = a[..., 2] * b[..., 0] - a[..., 0] * b[..., 2]
    out[..., 2] = a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]
    return out
