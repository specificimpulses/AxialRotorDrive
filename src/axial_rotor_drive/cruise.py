"""Forward-flight power for low-speed coaxial / multirotor cruise."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .units import RHO_SL


@dataclass(frozen=True)
class CruisePowerResult:
    velocity_mps: float
    induced_power_w: float
    profile_power_w: float
    parasite_power_w: float
    total_shaft_power_w: float
    hover_shaft_power_w: float
    power_ratio_to_hover: float
    advance_ratio: float


def glauert_induced_velocity(
    hover_induced_mps: float,
    velocity_mps: float,
) -> float:
    """Level-flight Glauert inflow (α ≈ 0)."""
    vh = hover_induced_mps
    v = velocity_mps
    return float(np.sqrt(np.sqrt((v**2 / 2.0) ** 2 + vh**4) - v**2 / 2.0))


def coaxial_cruise_power(
    *,
    total_thrust_n: float,
    radius_m: float,
    tip_speed_mps: float,
    velocity_mps: float,
    hover_shaft_power_w: float,
    interference_factor: float = 1.28,
    figure_of_merit: float = 0.70,
    thrust_split_upper: float = 0.5,
    solidity: float = 0.07,
    cd_profile: float = 0.012,
    fuselage_cd_s_m2: float = 0.12,
    kappa_induced: float = 1.15,
    rho: float = RHO_SL,
) -> CruisePowerResult:
    """
    Low-speed cruise shaft power for a coaxial pair.

    Induced: Glauert per rotor with coaxial interference on induced power.
    Profile: σ Cd/8 ρ A (ΩR)^3 (1 + 4.65 μ²) per rotor.
    Parasite: ½ ρ V³ (CdS).

    Hover FM is used only as a reference for `power_ratio_to_hover`.
    """
    if velocity_mps < 0:
        raise ValueError("velocity_mps must be >= 0")
    area = np.pi * radius_m**2
    t_u = total_thrust_n * thrust_split_upper
    t_l = total_thrust_n * (1.0 - thrust_split_upper)

    def one_rotor_induced(thrust: float) -> float:
        vh = np.sqrt(thrust / (2.0 * rho * area))
        vi = glauert_induced_velocity(vh, velocity_mps)
        return kappa_induced * thrust * vi

    p_ind = interference_factor * (one_rotor_induced(t_u) + one_rotor_induced(t_l))

    mu = velocity_mps / tip_speed_mps if tip_speed_mps > 0 else 0.0
    # Two rotors
    p_prof = (
        2.0
        * (solidity * cd_profile / 8.0)
        * rho
        * area
        * tip_speed_mps**3
        * (1.0 + 4.65 * mu**2)
    )
    p_par = 0.5 * rho * velocity_mps**3 * fuselage_cd_s_m2
    p_tot = p_ind + p_prof + p_par

    # Blend: never credit less than induced-only physics, but if the simple
    # profile model under-predicts vs known hover FM power, scale profile
    # so hover (V=0) matches the aero sizing hover power.
    p_hover_model = coaxial_cruise_power_raw_hover(
        total_thrust_n=total_thrust_n,
        radius_m=radius_m,
        tip_speed_mps=tip_speed_mps,
        interference_factor=interference_factor,
        thrust_split_upper=thrust_split_upper,
        solidity=solidity,
        cd_profile=cd_profile,
        kappa_induced=kappa_induced,
        rho=rho,
    )
    if p_hover_model > 1.0:
        scale = hover_shaft_power_w / p_hover_model
        p_ind *= scale
        p_prof *= scale
        # parasite unscaled (not present in hover calibration)
        p_tot = p_ind + p_prof + p_par

    return CruisePowerResult(
        velocity_mps=float(velocity_mps),
        induced_power_w=float(p_ind),
        profile_power_w=float(p_prof),
        parasite_power_w=float(p_par),
        total_shaft_power_w=float(p_tot),
        hover_shaft_power_w=float(hover_shaft_power_w),
        power_ratio_to_hover=float(p_tot / hover_shaft_power_w),
        advance_ratio=float(mu),
    )


def coaxial_cruise_power_raw_hover(
    *,
    total_thrust_n: float,
    radius_m: float,
    tip_speed_mps: float,
    interference_factor: float,
    thrust_split_upper: float,
    solidity: float,
    cd_profile: float,
    kappa_induced: float,
    rho: float,
) -> float:
    """Uncalibrated V=0 power used to match FM-based hover power."""
    area = np.pi * radius_m**2
    t_u = total_thrust_n * thrust_split_upper
    t_l = total_thrust_n * (1.0 - thrust_split_upper)
    p_ind = 0.0
    for thrust in (t_u, t_l):
        vh = np.sqrt(thrust / (2.0 * rho * area))
        p_ind += kappa_induced * thrust * vh
    p_ind *= interference_factor
    p_prof = 2.0 * (solidity * cd_profile / 8.0) * rho * area * tip_speed_mps**3
    return float(p_ind + p_prof)
