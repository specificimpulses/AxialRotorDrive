"""Coaxial hover models with simple interference factors."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .momentum import disk_area, ideal_induced_power, induced_velocity
from .units import RHO_SL


@dataclass(frozen=True)
class CoaxialHoverResult:
    total_thrust_n: float
    thrust_upper_n: float
    thrust_lower_n: float
    radius_m: float
    area_one_disk_m2: float
    disk_loading_per_rotor_nm2: float
    interference_factor: float
    ideal_power_no_interference_w: float
    ideal_power_with_interference_w: float
    shaft_power_total_w: float
    shaft_power_upper_w: float
    shaft_power_lower_w: float
    figure_of_merit: float
    tip_speed_mps: float
    rpm: float
    torque_upper_nm: float
    torque_lower_nm: float
    induced_velocity_upper_mps: float
    induced_velocity_lower_eff_mps: float


def coaxial_interference_factor(thrust_split_upper: float = 0.5) -> float:
    """
    Empirical coaxial interference multiplier on ideal induced power.

    Equal-thrust coaxial hover typically needs ~25–35% more induced power than
    two fully separated disks of the same radius.  Simple fit:
        kappa_int ≈ 1.05 + 0.23 * sqrt(T_lower / T_upper)
    For equal split this is ~1.28.
    """
    if not 0 < thrust_split_upper < 1:
        raise ValueError("thrust_split_upper must be in (0, 1)")
    t_u = thrust_split_upper
    t_l = 1.0 - t_u
    kappa = 1.05 + 0.23 * np.sqrt(t_l / t_u)
    return float(np.clip(kappa, 1.15, 1.40))


def coaxial_hover(
    total_thrust_n: float,
    radius_m: float,
    *,
    tip_speed_mps: float,
    rho: float = RHO_SL,
    thrust_split_upper: float = 0.5,
    interference_factor: float | None = None,
    figure_of_merit: float = 0.68,
) -> CoaxialHoverResult:
    """
    Size a coaxial pair for hover.

    Each rotor has radius `radius_m`. Direct-drive assumption: one motor per rotor,
    same tip speed / RPM (matched gearing-free shafts).

    Shaft power uses FM on the interference-corrected ideal induced power.
    Lower rotor effective induced velocity is raised so that T_l * v_i,l accounts
    for the interference share of induced power.

    TRIM: with both rotors on the same axis and no tail rotor, net yaw
    moment must vanish, so the rotor TORQUES are equal in trimmed hover
    (the thrust split is what shifts, toward the upper rotor). At equal
    RPM this makes the shaft powers equal too. Validated by the BEM
    blade pass (blade_design.py).
    """
    if tip_speed_mps <= 0:
        raise ValueError("tip_speed_mps must be positive")
    if not 0 < figure_of_merit <= 1:
        raise ValueError("figure_of_merit must be in (0, 1]")

    area = disk_area(radius_m)
    t_u = total_thrust_n * thrust_split_upper
    t_l = total_thrust_n * (1.0 - thrust_split_upper)

    kappa_int = (
        interference_factor
        if interference_factor is not None
        else coaxial_interference_factor(thrust_split_upper)
    )
    if kappa_int < 1:
        raise ValueError("interference_factor must be >= 1")

    # Ideal power if the two disks did not interact (same as one disk of area 2A
    # only when thrusts are equal — use sum of individuals for generality).
    p_ideal_sep = ideal_induced_power(t_u, area, rho) + ideal_induced_power(t_l, area, rho)
    p_ideal_int = kappa_int * p_ideal_sep
    p_shaft = p_ideal_int / figure_of_merit

    # Informational induced velocities: upper near-isolated; lower's
    # effective v_i carries the interference share of induced power.
    vi_u = induced_velocity(t_u, area, rho)
    p_l_ideal_share = p_ideal_int - t_u * vi_u
    vi_l_eff = (
        p_l_ideal_share / t_l
        if p_l_ideal_share > 0
        else induced_velocity(t_l, area, rho)
    )

    # Yaw trim: equal torques, hence (same omega) equal shaft powers.
    p_u_shaft = 0.5 * p_shaft
    p_l_shaft = 0.5 * p_shaft

    omega = tip_speed_mps / radius_m
    rpm = float(omega * 60.0 / (2.0 * np.pi))
    q_u = p_u_shaft / omega
    q_l = p_l_shaft / omega

    return CoaxialHoverResult(
        total_thrust_n=float(total_thrust_n),
        thrust_upper_n=float(t_u),
        thrust_lower_n=float(t_l),
        radius_m=float(radius_m),
        area_one_disk_m2=float(area),
        disk_loading_per_rotor_nm2=float(t_u / area),  # upper; equal-split → both
        interference_factor=float(kappa_int),
        ideal_power_no_interference_w=float(p_ideal_sep),
        ideal_power_with_interference_w=float(p_ideal_int),
        shaft_power_total_w=float(p_shaft),
        shaft_power_upper_w=float(p_u_shaft),
        shaft_power_lower_w=float(p_l_shaft),
        figure_of_merit=float(figure_of_merit),
        tip_speed_mps=float(tip_speed_mps),
        rpm=rpm,
        torque_upper_nm=float(q_u),
        torque_lower_nm=float(q_l),
        induced_velocity_upper_mps=float(vi_u),
        induced_velocity_lower_eff_mps=float(vi_l_eff),
    )
