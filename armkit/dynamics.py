"""Rigid-body dynamics by the recursive Newton-Euler algorithm.

Velocities and accelerations are passed outward from the base, then forces are
passed back from the tool. Each body's quantities are written in its own joint
frame. Gravity is included by accelerating the base upwards.
"""

import numpy as np

from armkit.model import DOF, Arm, Array
from armkit.so3 import cross, rotation

GRAVITY = 9.81


def inverse(arm: Arm, q: Array, qd: Array, qdd: Array, gravity: float = GRAVITY) -> Array:
    """Joint torques (N m) needed to produce the accelerations `qdd`."""
    rotations = [rotation(arm.axes[i], float(q[i])) for i in range(DOF)]
    omega, omega_dot = np.zeros(3), np.zeros(3)
    accel = np.array([0.0, 0.0, gravity])  # of the previous joint's origin
    forces, moments = [], []

    for i in range(DOF):
        r, axis, body = rotations[i].T, arm.axes[i], arm.bodies[i]
        offset = arm.offsets[i]
        accel = r @ (accel + cross(omega_dot, offset) + cross(omega, cross(omega, offset)))
        parent_omega = r @ omega
        omega = parent_omega + axis * qd[i]
        omega_dot = r @ omega_dot + cross(parent_omega, axis * qd[i]) + axis * qdd[i]
        accel_com = accel + cross(omega_dot, body.com) + cross(omega, cross(omega, body.com))
        forces.append(body.mass * accel_com)
        moments.append(body.inertia @ omega_dot + cross(omega, body.inertia @ omega))

    torque = np.zeros(DOF)
    force, moment = np.zeros(3), np.zeros(3)  # exerted on the next body
    for i in reversed(range(DOF)):
        if i + 1 < DOF:
            child_force = rotations[i + 1] @ force
            moment = rotations[i + 1] @ moment + cross(arm.offsets[i + 1], child_force)
            force = child_force
        moment = moment + moments[i] + cross(arm.bodies[i].com, forces[i])
        force = force + forces[i]
        torque[i] = moment @ arm.axes[i]
    return torque


def gravity_torque(arm: Arm, q: Array) -> Array:
    zero = np.zeros(DOF)
    return inverse(arm, q, zero, zero)


def mass_matrix(arm: Arm, q: Array) -> Array:
    zero = np.zeros(DOF)
    columns = [inverse(arm, q, zero, unit, gravity=0.0) for unit in np.eye(DOF)]
    return np.column_stack(columns)


def forward(arm: Arm, q: Array, qd: Array, torque: Array) -> Array:
    """Joint accelerations produced by the given torques."""
    bias = inverse(arm, q, qd, np.zeros(DOF))
    return np.asarray(np.linalg.solve(mass_matrix(arm, q), torque - bias))


def energy(arm: Arm, q: Array, qd: Array) -> tuple[float, float]:
    """Kinetic and potential energy in joules."""
    height = 0.0
    r, p = np.eye(3), np.zeros(3)
    for i in range(DOF):
        p = p + r @ arm.offsets[i]
        r = r @ rotation(arm.axes[i], float(q[i]))
        body = arm.bodies[i]
        height += body.mass * float((p + r @ body.com)[2])
    kinetic = 0.5 * float(qd @ mass_matrix(arm, q) @ qd)
    return kinetic, GRAVITY * height
