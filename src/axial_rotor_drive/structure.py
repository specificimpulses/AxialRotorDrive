"""Structural mass estimates for coaxial heavy-lift airframe."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class StructureEstimate:
    blades_kg: float
    hubs_kg: float
    mast_driveline_kg: float
    frame_kg: float
    landing_gear_attach_kg: float
    contingency_factor: float

    @property
    def required_kg(self) -> float:
        bare = (
            self.blades_kg
            + self.hubs_kg
            + self.mast_driveline_kg
            + self.frame_kg
            + self.landing_gear_attach_kg
        )
        return float(bare * self.contingency_factor)


@dataclass(frozen=True)
class StructureModel:
    """
    First-cut coaxial structure mass.

    Blade mass scales with disk area (composite areal density).
    Hub scales with continuous torque. Frame scales with rotor diameter
    (landing footprint / boom length). Attachment hardware is part of
    aircraft weigh-in per DARPA rules.
    """

    # Calibrated by the BEM blade pass (blade_design.py): structural
    # build-up (2g spar, CFRP skins, foam core, root fittings) gives
    # ~0.27 kg/m² of disk; 0.30 keeps margin over that build-up.
    blade_areal_kg_per_m2: float = 0.30
    hub_kg_per_nm: float = 0.010
    mast_base_kg: float = 0.6
    mast_kg_per_m_radius: float = 0.25
    frame_base_kg: float = 0.8
    frame_kg_per_m_diameter: float = 0.7
    gear_attach_base_kg: float = 1.0
    gear_attach_kg_per_kN_thrust: float = 0.20
    contingency_factor: float = 1.10
    n_rotors: int = 2

    def estimate(
        self,
        *,
        radius_m: float,
        torque_upper_nm: float,
        torque_lower_nm: float,
        hover_thrust_n: float,
    ) -> StructureEstimate:
        area = 3.141592653589793 * radius_m**2
        blades = self.n_rotors * self.blade_areal_kg_per_m2 * area
        hubs = self.hub_kg_per_nm * (torque_upper_nm + torque_lower_nm)
        mast = self.mast_base_kg + self.mast_kg_per_m_radius * radius_m
        frame = self.frame_base_kg + self.frame_kg_per_m_diameter * (2.0 * radius_m)
        gear = self.gear_attach_base_kg + self.gear_attach_kg_per_kN_thrust * (
            hover_thrust_n / 1000.0
        )
        return StructureEstimate(
            blades_kg=float(blades),
            hubs_kg=float(hubs),
            mast_driveline_kg=float(mast),
            frame_kg=float(frame),
            landing_gear_attach_kg=float(gear),
            contingency_factor=self.contingency_factor,
        )
