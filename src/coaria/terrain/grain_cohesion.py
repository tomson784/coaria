"""Cohesion and viscous damping between rigid pool grains. Pure NumPy.

Genesis 1.5.0's rigid solver has no cohesion, adhesion or rigid-rigid viscous contact parameter
(gs.materials.Rigid: rho, friction, torsional / rolling friction, coupling-only softness and
restitution; checked in the installed source), so the pool applies the bond forces itself as an
external force on each active grain every physics tick (held over the substeps of that tick).

Pair model, grains i and j with centre distance d, unit vector n (i to j) and volume-equivalent
radii a_i, a_j (sphere of the same hull volume):

    gap      = d - (a_i + a_j)
    w        = clip(1 - gap / range, 0, 1)          # 1 at / inside contact, 0 at gap >= range
    R*       = a_i a_j / (a_i + a_j)                 # reduced radius
    F_bond   = min(cohesion * pi R*^2, cap_g * m* * g)   # m* = m_i m_j / (m_i + m_j)
    f_i     += w F_bond n                             # attraction (equal and opposite on j)
    f_i     += w s_ij c m* (v_j - v_i)                # viscous: damps the relative velocity
    tau_i   += w s'_ij c I* (omega_j - omega_i)       # and the relative spin (I = 0.4 m a^2)

`cohesion` [Pa] is a bond strength per reduced contact area (kPa-equivalent), `range` [m] the gap
over which the bond decays to zero, `c` = viscous_damping [1/s] a relative-velocity damping rate.
s_ij <= 1 scales each pair so that, for every grain, sum_j s_ij c m* / m_i <= 0.5 / dt: the
explicit (held over the tick) damping then cannot overshoot, whatever the number of neighbours.
Every pair term is antisymmetric, so the forces sum to zero (momentum is conserved).

Visual / qualitative model: soil clods hold small clumps and do not roll like marbles. The values
are tuned by eye in short runs, not calibrated against soil tests.
"""
from __future__ import annotations

import numpy as np

G = 9.81
# safety cap of one bond: at most this many "g" of the reduced mass
BOND_CAP_G = 5.0
# explicit damping bound: per grain, the summed damping rate x dt stays below this
DAMPING_DT_MAX = 0.5


def cohesion_forces(pos: np.ndarray, vel: np.ndarray, radius: np.ndarray, mass: np.ndarray,
                    cohesion: float, cohesion_range: float, viscous_damping: float,
                    dt: float) -> np.ndarray:
    """Bond forces (N, 3) [N] on N grains (world frame); see `cohesion_wrench`."""
    return cohesion_wrench(pos, vel, radius, mass, cohesion, cohesion_range, viscous_damping,
                           dt)[0]


def cohesion_wrench(pos: np.ndarray, vel: np.ndarray, radius: np.ndarray, mass: np.ndarray,
                    cohesion: float, cohesion_range: float, viscous_damping: float, dt: float,
                    omega: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Bond forces and torques ((N, 3) [N], (N, 3) [N m]) on N grains, world frame. All pairs
    (N is the active part of a pool of ~60, so the N x N arrays stay small; no Python loop over
    pairs).

    pos, vel: (N, 3) [m, m/s]; radius: (N,) volume-equivalent radius [m]; mass: (N,) [kg];
    cohesion [Pa], cohesion_range [m], viscous_damping [1/s], dt: tick held by the force [s];
    omega: (N, 3) angular velocity [rad/s] or None. With omega, the viscous term also damps the
    relative spin of bonded grains (torque w s c_rot (omega_j - omega_i), c_rot = viscous x I*,
    I = 0.4 m a^2 of the volume-equivalent sphere), so a clump does not roll apart like marbles;
    the pair torques are equal and opposite as well."""
    pos = np.asarray(pos, float)
    n = len(pos)
    f = np.zeros((n, 3))
    tau = np.zeros((n, 3))
    if n < 2 or cohesion_range <= 0 or (cohesion <= 0 and viscous_damping <= 0):
        return f, tau
    vel = np.asarray(vel, float)
    a = np.asarray(radius, float)
    m = np.asarray(mass, float)
    d = pos[None, :, :] - pos[:, None, :]  # d[i, j] = p_j - p_i
    dist = np.linalg.norm(d, axis=2)
    np.fill_diagonal(dist, np.inf)
    gap = dist - (a[:, None] + a[None, :])
    w = np.clip(1.0 - gap / cohesion_range, 0.0, 1.0)  # diagonal: gap = inf -> 0
    if not w.any():
        return f, tau
    unit = d / np.where(dist > 1e-9, dist, np.inf)[:, :, None]
    m_red = m[:, None] * m[None, :] / (m[:, None] + m[None, :])
    if cohesion > 0:
        r_red = a[:, None] * a[None, :] / (a[:, None] + a[None, :])
        bond = np.minimum(cohesion * np.pi * r_red ** 2, BOND_CAP_G * m_red * G)
        f += ((w * bond)[:, :, None] * unit).sum(1)
    if viscous_damping > 0:
        lim = DAMPING_DT_MAX / dt

        def scaled(c, inert):  # pair coefficients scaled so no grain overshoots in one tick
            rate = c.sum(1) / inert  # summed damping rate of each grain [1/s]
            s_i = np.minimum(1.0, lim / np.maximum(rate, 1e-12))
            return np.minimum(s_i[:, None], s_i[None, :]) * c  # symmetric: momentum kept

        c = scaled(w * viscous_damping * m_red, m)  # [kg/s] per pair
        dv = vel[None, :, :] - vel[:, None, :]  # v_j - v_i
        f += (c[:, :, None] * dv).sum(1)
        if omega is not None:
            om = np.asarray(omega, float)
            inert = 0.4 * m * a ** 2
            i_red = inert[:, None] * inert[None, :] / (inert[:, None] + inert[None, :])
            cr = scaled(w * viscous_damping * i_red, inert)  # [kg m^2/s] per pair
            tau += (cr[:, :, None] * (om[None, :, :] - om[:, None, :])).sum(1)
    return f, tau


def equivalent_radius(radius: np.ndarray, unit_solid: np.ndarray) -> np.ndarray:
    """Radius of the sphere with the hull volume unit_solid x radius^3 (shape at unit radius)."""
    return np.asarray(radius, float) * (np.asarray(unit_solid, float) * 3 / (4 * np.pi)) ** (1 / 3)


__all__ = ["BOND_CAP_G", "DAMPING_DT_MAX", "cohesion_forces", "cohesion_wrench",
           "equivalent_radius"]
