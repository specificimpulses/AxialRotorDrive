"""Axial-flux motor mass estimates and geometry-backed propulsion sizing.

Direct-drive coaxial rotors run at low RPM (~1–2k), so **torque density**
(Nm/kg), not automotive peak kW/kg headlines, sizes the motor.

Tiers remain as quick mass priors; prefer `estimate_twin_propulsion_geometry`
once RPM/torque are known from the rotor aero model.
"""

from __future__ import annotations

from dataclasses import dataclass

from .afpm_geometry import (
    AfpmCooling,
    AfpmGeometry,
    AfpmTier,
    AfpmTopology,
    TIER_PEAK_RATIO,
    size_afpm_geometry,
)
from .afpm_detail import estimate_electrical, size_shared_od_pair

# Re-export for existing imports
__all__ = [
    "AfpmCooling",
    "AfpmTier",
    "AfpmTopology",
    "AfpmMotorEstimate",
    "TwinAfpmPropulsion",
    "TIER_CONTINUOUS_NM_PER_KG",
    "TIER_PEAK_RATIO",
    "DEFAULT_DC_BUS_V",
    "estimate_motor",
    "estimate_motor_geometry",
    "estimate_twin_propulsion",
    "estimate_twin_propulsion_geometry",
]

# Frozen electrical / packaging defaults for the 2:1 design
DEFAULT_DC_BUS_V = 200.0
DEFAULT_SHARED_OD = True

# Continuous torque density Nm/kg (active machine; excludes ESC) — prior only
TIER_CONTINUOUS_NM_PER_KG: dict[AfpmTier, float] = {
    AfpmTier.PRODUCTION: 12.0,
    AfpmTier.ADVANCED: 25.0,
    AfpmTier.NEXT_GEN: 38.0,
}


@dataclass(frozen=True)
class AfpmMotorEstimate:
    tier: AfpmTier
    continuous_torque_nm: float
    peak_torque_nm: float
    continuous_nm_per_kg: float
    mass_kg: float
    specific_power_cont_w_per_kg: float | None = None
    geometry: AfpmGeometry | None = None


@dataclass(frozen=True)
class TwinAfpmPropulsion:
    """Two direct-drive AFPMs (upper + lower) + ESC mass fraction."""

    upper: AfpmMotorEstimate
    lower: AfpmMotorEstimate
    esc_mass_kg: float
    tier: AfpmTier
    shared_od: bool = False
    dc_bus_v: float = DEFAULT_DC_BUS_V

    @property
    def motors_kg(self) -> float:
        return self.upper.mass_kg + self.lower.mass_kg

    @property
    def propulsion_kg(self) -> float:
        return self.motors_kg + self.esc_mass_kg


def estimate_motor(
    continuous_torque_nm: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    omega_rad_s: float | None = None,
) -> AfpmMotorEstimate:
    if continuous_torque_nm <= 0:
        raise ValueError("continuous_torque_nm must be positive")
    dens = TIER_CONTINUOUS_NM_PER_KG[tier]
    mass = continuous_torque_nm / dens
    peak = continuous_torque_nm * TIER_PEAK_RATIO[tier]
    sp = None
    if omega_rad_s is not None and omega_rad_s > 0:
        sp = (continuous_torque_nm * omega_rad_s) / mass
    return AfpmMotorEstimate(
        tier=tier,
        continuous_torque_nm=float(continuous_torque_nm),
        peak_torque_nm=float(peak),
        continuous_nm_per_kg=float(dens),
        mass_kg=float(mass),
        specific_power_cont_w_per_kg=float(sp) if sp is not None else None,
    )


def estimate_motor_geometry(
    continuous_torque_nm: float,
    rpm: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
    topology: AfpmTopology = AfpmTopology.DUAL_ROTOR,
) -> AfpmMotorEstimate:
    geom = size_afpm_geometry(
        continuous_torque_nm,
        rpm,
        tier=tier,
        cooling=cooling,
        topology=topology,
    )
    sp = geom.continuous_power_w / geom.total_mass_kg
    return AfpmMotorEstimate(
        tier=tier,
        continuous_torque_nm=geom.continuous_torque_nm,
        peak_torque_nm=geom.peak_torque_nm,
        continuous_nm_per_kg=geom.continuous_nm_per_kg,
        mass_kg=geom.total_mass_kg,
        specific_power_cont_w_per_kg=float(sp),
        geometry=geom,
    )


def estimate_twin_propulsion(
    torque_upper_nm: float,
    torque_lower_nm: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    omega_rad_s: float | None = None,
    esc_mass_fraction: float = 0.35,
) -> TwinAfpmPropulsion:
    """Density-tier prior (no geometry)."""
    upper = estimate_motor(torque_upper_nm, tier=tier, omega_rad_s=omega_rad_s)
    lower = estimate_motor(torque_lower_nm, tier=tier, omega_rad_s=omega_rad_s)
    esc = esc_mass_fraction * (upper.mass_kg + lower.mass_kg)
    return TwinAfpmPropulsion(
        upper=upper, lower=lower, esc_mass_kg=float(esc), tier=tier
    )


def estimate_twin_propulsion_geometry(
    torque_upper_nm: float,
    torque_lower_nm: float,
    rpm: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
    topology: AfpmTopology = AfpmTopology.DUAL_ROTOR,
    shared_od: bool = DEFAULT_SHARED_OD,
    dc_bus_v: float = DEFAULT_DC_BUS_V,
    esc_mass_fraction: float = 0.28,
) -> TwinAfpmPropulsion:
    """
    Geometry-backed mass for upper/lower direct-drive AFPMs.

    Default: shared OD (lower sets diameter) and 200 V DC bus.
    """
    if shared_od:
        g_u, g_l = size_shared_od_pair(
            torque_upper_nm,
            torque_lower_nm,
            rpm,
            tier=tier,
            cooling=cooling,
        )
        upper = AfpmMotorEstimate(
            tier=tier,
            continuous_torque_nm=g_u.continuous_torque_nm,
            peak_torque_nm=g_u.peak_torque_nm,
            continuous_nm_per_kg=g_u.continuous_nm_per_kg,
            mass_kg=g_u.total_mass_kg,
            specific_power_cont_w_per_kg=g_u.continuous_power_w / g_u.total_mass_kg,
            geometry=g_u,
        )
        lower = AfpmMotorEstimate(
            tier=tier,
            continuous_torque_nm=g_l.continuous_torque_nm,
            peak_torque_nm=g_l.peak_torque_nm,
            continuous_nm_per_kg=g_l.continuous_nm_per_kg,
            mass_kg=g_l.total_mass_kg,
            specific_power_cont_w_per_kg=g_l.continuous_power_w / g_l.total_mass_kg,
            geometry=g_l,
        )
    else:
        upper = estimate_motor_geometry(
            torque_upper_nm, rpm, tier=tier, cooling=cooling, topology=topology
        )
        lower = estimate_motor_geometry(
            torque_lower_nm, rpm, tier=tier, cooling=cooling, topology=topology
        )
    esc = esc_mass_fraction * (upper.mass_kg + lower.mass_kg)
    # Touch electrical estimate so dc_bus is validated early
    if upper.geometry is not None:
        estimate_electrical(upper.geometry, dc_bus_v=dc_bus_v)
    if lower.geometry is not None:
        estimate_electrical(lower.geometry, dc_bus_v=dc_bus_v)
    return TwinAfpmPropulsion(
        upper=upper,
        lower=lower,
        esc_mass_kg=float(esc),
        tier=tier,
        shared_od=shared_od,
        dc_bus_v=float(dc_bus_v),
    )
