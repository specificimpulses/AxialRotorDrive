"""Actuator-disk / momentum theory for hover."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .units import RHO_SL


@dataclass(frozen=True)
class MomentumHoverResult:
    thrust_n: float
    radius_m: float
    area_m2: float
    disk_loading_nm2: float
    induced_velocity_mps: float
    ideal_induced_power_w: float
    induced_power_w: float
    figure_of_merit: float
    total_power_w: float
    tip_speed_mps: float | None = None
    rpm: float | None = None
    torque_nm: float | None = None


def disk_area(radius_m: float) -> float:
    return float(np.pi * radius_m**2)


def induced_velocity(thrust_n: float, area_m2: float, rho: float = RHO_SL) -> float:
    """Hover induced velocity for an isolated actuator disk."""
    if thrust_n <= 0 or area_m2 <= 0:
        raise ValueError("thrust and area must be positive")
    return float(np.sqrt(thrust_n / (2.0 * rho * area_m2)))


def ideal_induced_power(thrust_n: float, area_m2: float, rho: float = RHO_SL) -> float:
    vi = induced_velocity(thrust_n, area_m2, rho)
    return float(thrust_n * vi)


def momentum_hover(
    thrust_n: float,
    radius_m: float,
    *,
    rho: float = RHO_SL,
    kappa: float = 1.15,
    figure_of_merit: float = 0.70,
    tip_speed_mps: float | None = None,
) -> MomentumHoverResult:
    """
    Isolated rotor hover power from momentum theory.

    kappa: induced-power factor (non-uniform inflow / tip loss), typically 1.1–1.2
    figure_of_merit: P_ideal / P_shaft for the rotor (includes profile + induced excess)
    """
    if not 0 < figure_of_merit <= 1:
        raise ValueError("figure_of_merit must be in (0, 1]")
    if kappa < 1:
        raise ValueError("kappa should be >= 1")

    area = disk_area(radius_m)
    vi = induced_velocity(thrust_n, area, rho)
    p_ideal = thrust_n * vi
    p_induced = kappa * p_ideal
    # FM = P_ideal / P_shaft  =>  P_shaft = P_ideal / FM
    # Keep kappa as a diagnostic; shaft power is anchored to FM for sizing.
    p_shaft = p_ideal / figure_of_merit

    rpm = None
    torque = None
    if tip_speed_mps is not None:
        if tip_speed_mps <= 0:
            raise ValueError("tip_speed_mps must be positive")
        omega = tip_speed_mps / radius_m
        rpm = float(omega * 60.0 / (2.0 * np.pi))
        torque = float(p_shaft / omega)

    return MomentumHoverResult(
        thrust_n=float(thrust_n),
        radius_m=float(radius_m),
        area_m2=float(area),
        disk_loading_nm2=float(thrust_n / area),
        induced_velocity_mps=float(vi),
        ideal_induced_power_w=float(p_ideal),
        induced_power_w=float(p_induced),
        figure_of_merit=float(figure_of_merit),
        total_power_w=float(p_shaft),
        tip_speed_mps=tip_speed_mps,
        rpm=rpm,
        torque_nm=torque,
    )


def radius_for_disk_loading(thrust_n: float, disk_loading_nm2: float) -> float:
    if disk_loading_nm2 <= 0:
        raise ValueError("disk_loading must be positive")
    area = thrust_n / disk_loading_nm2
    return float(np.sqrt(area / np.pi))
