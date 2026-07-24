"""Simple blade-element / momentum hover check for a single rotor."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import brentq

from .units import RHO_SL


@dataclass(frozen=True)
class BladeGeometry:
    radius_m: float
    n_blades: int
    root_cutout: float = 0.15  # r/R
    chord_root_m: float = 0.08
    chord_tip_m: float = 0.04
    twist_root_deg: float = 16.0
    twist_tip_deg: float = 6.0
    cl_alpha: float = 5.7  # per rad, 2-D
    cd0: float = 0.012
    cd_k: float = 0.0  # quadratic drag polar: cd = cd0 + cd_k·cl²
    alpha0_deg: float = -2.0
    twist_hyperbolic: bool = False  # ideal-ish washout instead of linear


@dataclass(frozen=True)
class BEMHoverResult:
    thrust_n: float
    torque_nm: float
    power_w: float
    rpm: float
    tip_speed_mps: float
    mean_inflow_ratio: float
    figure_of_merit_vs_ideal: float


def _chord(geom: BladeGeometry, r_over_r: float) -> float:
    return geom.chord_root_m + (geom.chord_tip_m - geom.chord_root_m) * (
        (r_over_r - geom.root_cutout) / (1.0 - geom.root_cutout)
    )


def _twist_rad(geom: BladeGeometry, r_over_r: float) -> float:
    t0 = np.deg2rad(geom.twist_root_deg)
    t1 = np.deg2rad(geom.twist_tip_deg)
    if geom.twist_hyperbolic:
        # θ(x) = θ_tip + Δθ·(1/x − 1)/(1/x_root − 1): ideal-style washout
        g = (1.0 / max(r_over_r, geom.root_cutout) - 1.0) / (
            1.0 / geom.root_cutout - 1.0
        )
        return float(t1 + (t0 - t1) * g)
    frac = (r_over_r - geom.root_cutout) / (1.0 - geom.root_cutout)
    return float(t0 + (t1 - t0) * frac)


def _prandtl_tip_loss(n_blades: int, r_over_r: float, inflow: float) -> float:
    """Prandtl tip-loss F. `inflow` is local inflow ratio λ."""
    if r_over_r >= 0.999 or inflow <= 1e-9:
        return 1e-3
    f = (n_blades / 2.0) * (1.0 - r_over_r) / max(inflow, 1e-6)
    f = np.clip(f, 0.0, 50.0)
    return float(np.clip((2.0 / np.pi) * np.arccos(np.exp(-f)), 0.05, 1.0))


def bem_hover(
    geom: BladeGeometry,
    rpm: float,
    *,
    rho: float = RHO_SL,
    n_elements: int = 40,
    axial_inflow_mps: float = 0.0,
    axial_inflow_inner_frac: float = 1.0,
) -> BEMHoverResult:
    """
    Hover BEM with annulus momentum iteration and Prandtl tip loss.

    Linear aero: Cl = cl_alpha * (alpha - alpha0), Cd = cd0 + cd_k·Cl².
    `axial_inflow_mps` adds an external axial velocity (upper-rotor wake for
    the lower coaxial rotor) inside r/R ≤ `axial_inflow_inner_frac`; the
    momentum balance then follows the climb form dT = 4πrρ(V+v)v F.
    First-cut torque/power check — not a detailed airfoil design tool.
    """
    if rpm <= 0:
        raise ValueError("rpm must be positive")
    omega = rpm * 2.0 * np.pi / 60.0
    tip_speed = omega * geom.radius_m
    rs = np.linspace(geom.root_cutout, 0.999, n_elements) * geom.radius_m
    dr = float(rs[1] - rs[0])

    thrust = 0.0
    torque = 0.0
    inflow_sum = 0.0
    alpha0 = np.deg2rad(geom.alpha0_deg)

    for r in rs:
        x = r / geom.radius_m
        chord = _chord(geom, x)
        theta = _twist_rad(geom, x)
        v_ext = axial_inflow_mps if x <= axial_inflow_inner_frac else 0.0

        def residual(lam: float) -> float:
            v_ind = lam * tip_speed
            ur = v_ext + v_ind
            lam_tot = ur / tip_speed
            f = _prandtl_tip_loss(geom.n_blades, x, lam_tot)
            ut = omega * r
            w = np.hypot(ut, ur)
            phi = np.arctan2(ur, ut)
            cl = geom.cl_alpha * (theta - phi - alpha0)
            cd = geom.cd0 + geom.cd_k * cl**2
            dT_be = (
                0.5
                * rho
                * w**2
                * chord
                * geom.n_blades
                * (cl * np.cos(phi) - cd * np.sin(phi))
            )
            # climb-form momentum with tip loss (V=0 recovers hover form)
            dT_mom = 4.0 * np.pi * r * rho * (v_ext + v_ind) * v_ind * f
            return float(dT_be - dT_mom)

        try:
            lam = brentq(residual, 1e-4, 0.5, maxiter=80)
        except ValueError:
            lam = 0.05

        v_ind = lam * tip_speed
        ur = v_ext + v_ind
        f = _prandtl_tip_loss(geom.n_blades, x, ur / tip_speed)
        ut = omega * r
        w = np.hypot(ut, ur)
        phi = np.arctan2(ur, ut)
        cl = geom.cl_alpha * (theta - phi - alpha0)
        cd = geom.cd0 + geom.cd_k * cl**2
        dL = 0.5 * rho * w**2 * chord * cl
        dD = 0.5 * rho * w**2 * chord * cd
        dT = geom.n_blades * (dL * np.cos(phi) - dD * np.sin(phi)) * dr
        dQ = geom.n_blades * (dL * np.sin(phi) + dD * np.cos(phi)) * r * dr
        # Tip loss is already in the momentum-side inflow (F in residual);
        # the blade-element dT stands as-is — multiplying by F again would
        # double-count the loss.
        thrust += dT
        torque += dQ
        inflow_sum += lam

    power = torque * omega
    area = np.pi * geom.radius_m**2
    p_ideal = thrust * np.sqrt(thrust / (2.0 * rho * area)) if thrust > 0 else 0.0
    fm = p_ideal / power if power > 0 else 0.0

    return BEMHoverResult(
        thrust_n=float(thrust),
        torque_nm=float(torque),
        power_w=float(power),
        rpm=float(rpm),
        tip_speed_mps=float(tip_speed),
        mean_inflow_ratio=float(inflow_sum / n_elements),
        figure_of_merit_vs_ideal=float(fm),
    )


def rpm_for_thrust(
    geom: BladeGeometry,
    target_thrust_n: float,
    *,
    rpm_min: float = 200.0,
    rpm_max: float = 4000.0,
    rho: float = RHO_SL,
) -> BEMHoverResult:
    """Find RPM that yields target hover thrust."""

    def err(rpm: float) -> float:
        return bem_hover(geom, rpm, rho=rho).thrust_n - target_thrust_n

    e_lo, e_hi = err(rpm_min), err(rpm_max)
    if e_lo > 0:
        raise ValueError("target thrust below thrust at rpm_min")
    if e_hi < 0:
        raise ValueError("target thrust above thrust at rpm_max; raise solidity or rpm_max")
    rpm = brentq(err, rpm_min, rpm_max, maxiter=60)
    return bem_hover(geom, rpm, rho=rho)
