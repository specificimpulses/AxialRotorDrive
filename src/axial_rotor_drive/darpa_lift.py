"""DARPA Lift Challenge mission constants and energy model.

Sources (draft rules / competitor guide, as of 2026):
  - Aircraft (all components + energy store, excl. payload) < 55 lb
  - Qualifying payload ≥ 110 lb  →  payload/aircraft ≥ 2:1 at the limit
  - Score = payload / aircraft mass
  - Course: 5 nmi in ≤ 30 min; 4 nmi loaded + 1 nmi unloaded
  - Cruise altitude 250 ft AGL (±50 ft)
"""

from __future__ import annotations

from dataclasses import dataclass

from .cruise import coaxial_cruise_power
from .units import G0, lb_to_kg

# --- Official-ish challenge anchors ---
AIRCRAFT_MAX_LB = 54.9  # strictly under 55 lb weigh-in
PAYLOAD_QUALIFY_LB = 110.0
COURSE_NMI = 5.0
LOADED_NMI = 4.0
UNLOADED_NMI = 1.0
TIME_LIMIT_MIN = 30.0
CRUISE_ALT_FT = 250.0

NMI_TO_M = 1852.0
FT_TO_M = 0.3048


@dataclass(frozen=True)
class DarpaLiftMission:
    """Parametric mission used for energy sizing (defaults = challenge)."""

    payload_lb: float = PAYLOAD_QUALIFY_LB
    aircraft_lb: float = AIRCRAFT_MAX_LB
    loaded_nmi: float = LOADED_NMI
    unloaded_nmi: float = UNLOADED_NMI
    time_limit_min: float = TIME_LIMIT_MIN
    cruise_alt_ft: float = CRUISE_ALT_FT
    # Design cruise: finish with margin inside the 30 min cap
    design_time_min: float = 18.0
    climb_rate_mps: float = 2.5
    # If set, overrides physics cruise with a constant * hover power
    cruise_power_ratio: float | None = None
    # Extra hover-equivalent time for TO / payload drop / landing
    hover_overhead_loaded_s: float = 75.0
    hover_overhead_unloaded_s: float = 45.0
    hover_margin: float = 1.12

    @property
    def payload_kg(self) -> float:
        return lb_to_kg(self.payload_lb)

    @property
    def aircraft_kg(self) -> float:
        return lb_to_kg(self.aircraft_lb)

    @property
    def payload_ratio(self) -> float:
        return self.payload_lb / self.aircraft_lb

    @property
    def loaded_mass_kg(self) -> float:
        return self.payload_kg + self.aircraft_kg

    @property
    def cruise_speed_mps(self) -> float:
        dist_m = (self.loaded_nmi + self.unloaded_nmi) * NMI_TO_M
        return dist_m / (self.design_time_min * 60.0)

    @property
    def min_speed_for_limit_mps(self) -> float:
        dist_m = (self.loaded_nmi + self.unloaded_nmi) * NMI_TO_M
        return dist_m / (self.time_limit_min * 60.0)

    @property
    def climb_height_m(self) -> float:
        return self.cruise_alt_ft * FT_TO_M

    @property
    def climb_time_s(self) -> float:
        return self.climb_height_m / self.climb_rate_mps

    def qualifies_ratio(self) -> bool:
        return (
            self.aircraft_lb < 55.0 + 1e-9
            and self.payload_lb + 1e-9 >= PAYLOAD_QUALIFY_LB
            and self.payload_ratio + 1e-9 >= 2.0
        )


@dataclass(frozen=True)
class MissionEnergyResult:
    cruise_speed_mps: float
    cruise_speed_kt: float
    loaded_cruise_s: float
    unloaded_cruise_s: float
    climb_s: float
    shaft_energy_wh: float
    elec_energy_wh: float
    peak_shaft_power_w: float
    mean_shaft_power_w: float
    mission_time_min: float
    within_time_limit: bool
    cruise_power_loaded_w: float
    cruise_power_unloaded_w: float
    cruise_ratio_loaded: float


def _hover_power_scale(thrust_n: float, ref_thrust_n: float, ref_power_w: float) -> float:
    """Momentum scaling: P ∝ T^{3/2} at fixed disk area."""
    if ref_thrust_n <= 0:
        raise ValueError("ref_thrust_n must be positive")
    return float(ref_power_w * (thrust_n / ref_thrust_n) ** 1.5)


def mission_energy(
    mission: DarpaLiftMission,
    *,
    hover_shaft_power_loaded_w: float,
    hover_thrust_loaded_n: float,
    radius_m: float,
    tip_speed_mps: float,
    interference_factor: float = 1.28,
    figure_of_merit: float = 0.70,
    electrical_efficiency: float = 0.85,
) -> MissionEnergyResult:
    """
    Energy for the DARPA circuit.

    Cruise power from Glauert coaxial model (unless cruise_power_ratio override).
    Climb adds W·V_climb on top of hover for the climb segment.
    """
    if electrical_efficiency <= 0 or electrical_efficiency > 1:
        raise ValueError("electrical_efficiency must be in (0, 1]")

    w_loaded = mission.loaded_mass_kg * G0
    w_air = mission.aircraft_kg * G0
    t_unloaded = w_air * mission.hover_margin
    p_hover_unloaded = _hover_power_scale(
        t_unloaded, hover_thrust_loaded_n, hover_shaft_power_loaded_w
    )

    v = mission.cruise_speed_mps
    if mission.cruise_power_ratio is not None:
        p_cruise_loaded = mission.cruise_power_ratio * hover_shaft_power_loaded_w
        p_cruise_unloaded = mission.cruise_power_ratio * p_hover_unloaded
        ratio_loaded = mission.cruise_power_ratio
    else:
        p_hover_loaded_weight = hover_shaft_power_loaded_w * (
            w_loaded / hover_thrust_loaded_n
        ) ** 1.5
        p_hover_unloaded_weight = p_hover_unloaded * (w_air / t_unloaded) ** 1.5
        loaded = coaxial_cruise_power(
            total_thrust_n=w_loaded,
            radius_m=radius_m,
            tip_speed_mps=tip_speed_mps,
            velocity_mps=v,
            hover_shaft_power_w=p_hover_loaded_weight,
            interference_factor=interference_factor,
            figure_of_merit=figure_of_merit,
        )
        unloaded = coaxial_cruise_power(
            total_thrust_n=w_air,
            radius_m=radius_m,
            tip_speed_mps=tip_speed_mps,
            velocity_mps=v,
            hover_shaft_power_w=p_hover_unloaded_weight,
            interference_factor=interference_factor,
            figure_of_merit=figure_of_merit,
        )
        p_cruise_loaded = loaded.total_shaft_power_w
        p_cruise_unloaded = unloaded.total_shaft_power_w
        ratio_loaded = loaded.power_ratio_to_hover

    t_loaded = mission.loaded_nmi * NMI_TO_M / v
    t_unloaded_leg = mission.unloaded_nmi * NMI_TO_M / v
    t_climb = mission.climb_time_s
    p_climb = hover_shaft_power_loaded_w + w_loaded * mission.climb_rate_mps

    e_shaft_j = (
        p_cruise_loaded * t_loaded
        + p_cruise_unloaded * t_unloaded_leg
        + p_climb * t_climb
        + hover_shaft_power_loaded_w * mission.hover_overhead_loaded_s
        + p_hover_unloaded * mission.hover_overhead_unloaded_s
    )
    e_shaft_wh = e_shaft_j / 3600.0
    e_elec_wh = e_shaft_wh / electrical_efficiency

    mission_s = (
        t_loaded
        + t_unloaded_leg
        + t_climb
        + mission.hover_overhead_loaded_s
        + mission.hover_overhead_unloaded_s
    )
    peak = max(
        hover_shaft_power_loaded_w,
        p_climb,
        p_cruise_loaded,
        p_cruise_unloaded,
        p_hover_unloaded,
    )
    return MissionEnergyResult(
        cruise_speed_mps=float(v),
        cruise_speed_kt=float(v * 1.94384),
        loaded_cruise_s=float(t_loaded),
        unloaded_cruise_s=float(t_unloaded_leg),
        climb_s=float(t_climb),
        shaft_energy_wh=float(e_shaft_wh),
        elec_energy_wh=float(e_elec_wh),
        peak_shaft_power_w=float(peak),
        mean_shaft_power_w=float(e_shaft_j / mission_s),
        mission_time_min=float(mission_s / 60.0),
        within_time_limit=mission_s / 60.0 <= mission.time_limit_min + 1e-9,
        cruise_power_loaded_w=float(p_cruise_loaded),
        cruise_power_unloaded_w=float(p_cruise_unloaded),
        cruise_ratio_loaded=float(ratio_loaded),
    )
