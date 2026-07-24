"""Vehicle mass budget and coaxial rotor sizing for DARPA Lift-style missions."""

from __future__ import annotations

from dataclasses import dataclass

from .afpm import (
    DEFAULT_DC_BUS_V,
    DEFAULT_SHARED_OD,
    AfpmTier,
    TwinAfpmPropulsion,
    estimate_twin_propulsion,
    estimate_twin_propulsion_geometry,
)
from .afpm_detail import estimate_electrical
from .afpm_geometry import (
    AfpmCooling,
    AfpmThermalResult,
    AfpmTopology,
    OIL_LOOP_MASS_KG,
    evaluate_mission_thermal,
    format_afpm_report,
)
from .coaxial import CoaxialHoverResult, coaxial_hover
from .darpa_lift import (
    AIRCRAFT_MAX_LB,
    DarpaLiftMission,
    MissionEnergyResult,
    mission_energy,
)
from .momentum import radius_for_disk_loading
from .structure import StructureEstimate, StructureModel
from .units import G0, RHO_SL, kg_to_lb, lb_to_kg


@dataclass(frozen=True)
class BatteryModel:
    """Pack-level energy / power model."""

    specific_energy_wh_kg: float = 260.0  # ambitious but plausible 2026 pack
    specific_power_w_kg: float = 2000.0
    usable_fraction: float = 0.80
    electrical_efficiency: float = 0.88

    def mass_for_energy_wh(self, elec_energy_wh: float) -> float:
        return float(
            elec_energy_wh / (self.specific_energy_wh_kg * self.usable_fraction)
        )

    def mass_for_power_w(self, shaft_power_w: float) -> float:
        p_elec = shaft_power_w / self.electrical_efficiency
        return float(p_elec / self.specific_power_w_kg)


@dataclass(frozen=True)
class MassBudget:
    """
    DARPA Lift mass accounting:

      aircraft = structure_required + structure_margin + propulsion
                 + avionics + battery
      score ratio = payload / aircraft
    """

    payload_kg: float
    structure_required_kg: float
    structure_margin_kg: float
    propulsion_kg: float
    avionics_kg: float
    battery_kg: float
    hover_margin: float = 1.12

    @property
    def airframe_kg(self) -> float:
        return self.structure_required_kg + max(self.structure_margin_kg, 0.0)

    @property
    def aircraft_kg(self) -> float:
        """Declared weigh-in if feasible; else minimum mass to build required structure."""
        return (
            self.structure_required_kg
            + self.propulsion_kg
            + self.avionics_kg
            + self.battery_kg
            + max(self.structure_margin_kg, 0.0)
        )

    @property
    def all_up_kg(self) -> float:
        return self.payload_kg + self.aircraft_kg

    @property
    def payload_ratio(self) -> float:
        return self.payload_kg / self.aircraft_kg

    @property
    def hover_thrust_n(self) -> float:
        return self.all_up_kg * G0 * self.hover_margin


@dataclass(frozen=True)
class MissionSizingResult:
    mission: DarpaLiftMission
    budget: MassBudget
    coaxial: CoaxialHoverResult
    energy: MissionEnergyResult
    propulsion: TwinAfpmPropulsion
    structure: StructureEstimate
    disk_loading_nm2: float
    tip_speed_mps: float
    tip_mach: float
    battery_energy_kg: float
    battery_power_kg: float
    aircraft_limit_lb: float
    meets_aircraft_limit: bool
    meets_payload_ratio: bool
    meets_time_limit: bool
    meets_structure: bool
    meets_thermal: bool
    feasible: bool
    cooling: AfpmCooling
    thermal_upper: AfpmThermalResult | None = None
    thermal_lower: AfpmThermalResult | None = None


# Refined 2:1 baseline — air short-duty AFPM, shared OD, 200 V bus.
# Design point re-traded with the BEM blade pass (blade_design.py):
# FM is the BEM-achieved value at DL=110/Vtip=160 (0.739, booked 0.735
# for margin); the trade surface is flat within ±0.1 kg over
# DL 100–120, Vtip 150–170.
# AFPM λ=Din/Dout frozen at 0.74 for max rotating carrier-web track
# (axial-flux linear pitch actuator, two carriages) under a 20 mm
# active radial-build floor — see canvases/motor-id-pitch-envelope.
REFINED_2TO1 = {
    "disk_loading_nm2": 110.0,
    "tip_speed_mps": 160.0,
    "figure_of_merit": 0.735,
    "afpm_diameter_ratio": 0.74,
    "afpm_tier": AfpmTier.ADVANCED,
    "afpm_cooling": AfpmCooling.AIR_SHORT_DUTY,
    "design_time_min": 14.0,
    "shared_od": True,
    "dc_bus_v": 200.0,
}


def size_darpa_lift(
    *,
    mission: DarpaLiftMission | None = None,
    disk_loading_nm2: float = REFINED_2TO1["disk_loading_nm2"],
    tip_speed_mps: float = REFINED_2TO1["tip_speed_mps"],
    figure_of_merit: float = REFINED_2TO1["figure_of_merit"],
    thrust_split_upper: float = 0.5,
    afpm_tier: AfpmTier = AfpmTier.ADVANCED,
    afpm_cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
    afpm_topology: AfpmTopology = AfpmTopology.DUAL_ROTOR,
    use_afpm_geometry: bool = True,
    shared_od: bool = DEFAULT_SHARED_OD,
    dc_bus_v: float = DEFAULT_DC_BUS_V,
    avionics_kg: float = 1.0,
    battery: BatteryModel | None = None,
    structure_model: StructureModel | None = None,
    rho: float = RHO_SL,
) -> MissionSizingResult:
    """
    Size coaxial aero + AFPM + battery + required structure at fixed aircraft mass.

    Default AFPM cooling is air short-duty: loadings sized for a ~15–20 min
    sortie with prop-wash convection — no oil pump/HX in the mass budget.
    """
    m = mission or DarpaLiftMission(
        design_time_min=float(REFINED_2TO1["design_time_min"])
    )
    batt = battery or BatteryModel()
    struct_model = structure_model or StructureModel()

    payload_kg = m.payload_kg
    aircraft_cap_kg = m.aircraft_kg

    b_kg = max(3.0, aircraft_cap_kg * 0.25)
    prop: TwinAfpmPropulsion | None = None
    coax: CoaxialHoverResult | None = None
    energy: MissionEnergyResult | None = None
    structure: StructureEstimate | None = None
    b_energy = b_kg
    b_power = b_kg
    hover_thrust = (payload_kg + aircraft_cap_kg) * G0 * m.hover_margin

    for _ in range(50):
        t_one = hover_thrust * thrust_split_upper
        radius = radius_for_disk_loading(t_one, disk_loading_nm2)
        coax = coaxial_hover(
            hover_thrust,
            radius,
            tip_speed_mps=tip_speed_mps,
            rho=rho,
            thrust_split_upper=thrust_split_upper,
            figure_of_merit=figure_of_merit,
        )
        omega = tip_speed_mps / radius
        if use_afpm_geometry:
            prop = estimate_twin_propulsion_geometry(
                coax.torque_upper_nm,
                coax.torque_lower_nm,
                coax.rpm,
                tier=afpm_tier,
                cooling=afpm_cooling,
                topology=afpm_topology,
                shared_od=shared_od,
                dc_bus_v=dc_bus_v,
            )
        else:
            prop = estimate_twin_propulsion(
                coax.torque_upper_nm,
                coax.torque_lower_nm,
                tier=afpm_tier,
                omega_rad_s=omega,
            )
        structure = struct_model.estimate(
            radius_m=radius,
            torque_upper_nm=coax.torque_upper_nm,
            torque_lower_nm=coax.torque_lower_nm,
            hover_thrust_n=hover_thrust,
        )
        energy = mission_energy(
            m,
            hover_shaft_power_loaded_w=coax.shaft_power_total_w,
            hover_thrust_loaded_n=hover_thrust,
            radius_m=radius,
            tip_speed_mps=tip_speed_mps,
            interference_factor=coax.interference_factor,
            figure_of_merit=figure_of_merit,
            electrical_efficiency=batt.electrical_efficiency,
        )
        b_energy = batt.mass_for_energy_wh(energy.elec_energy_wh)
        b_power = batt.mass_for_power_w(energy.peak_shaft_power_w)
        b_next = max(b_energy, b_power)
        if abs(b_next - b_kg) < 1e-3:
            b_kg = b_next
            break
        b_kg = 0.5 * b_kg + 0.5 * b_next
    else:
        b_kg = b_next

    assert coax is not None and prop is not None and energy is not None
    assert structure is not None

    cooling_overhead_kg = (
        OIL_LOOP_MASS_KG if afpm_cooling == AfpmCooling.OIL_CONTINUOUS else 0.0
    )
    used = (
        b_kg
        + prop.propulsion_kg
        + avionics_kg
        + structure.required_kg
        + cooling_overhead_kg
    )
    margin = aircraft_cap_kg - used
    budget = MassBudget(
        payload_kg=payload_kg,
        structure_required_kg=structure.required_kg,
        structure_margin_kg=margin,
        propulsion_kg=prop.propulsion_kg + cooling_overhead_kg,
        avionics_kg=avionics_kg,
        battery_kg=b_kg,
        hover_margin=m.hover_margin,
    )
    meets_structure = margin >= -1e-6
    # True aircraft mass if we build the required structure (may exceed cap)
    true_aircraft_kg = used if margin < 0 else aircraft_cap_kg
    meets_limit = true_aircraft_kg <= lb_to_kg(55.0) + 1e-6 and meets_structure
    meets_ratio = (
        payload_kg / true_aircraft_kg + 1e-9 >= 2.0 and m.payload_lb + 1e-9 >= 110.0
    )

    thermal_upper = None
    thermal_lower = None
    meets_thermal = True
    if (
        use_afpm_geometry
        and prop.upper.geometry is not None
        and prop.lower.geometry is not None
    ):
        # Split shaft energy by continuous power share (same RPM ⇒ torque share)
        p_u = prop.upper.geometry.continuous_power_w
        p_l = prop.lower.geometry.continuous_power_w
        p_tot = p_u + p_l
        e_shaft_j = energy.shaft_energy_wh * 3600.0
        t_mis = energy.mission_time_min * 60.0
        e_u = e_shaft_j * (p_u / p_tot)
        e_l = e_shaft_j * (p_l / p_tot)
        thermal_upper = evaluate_mission_thermal(
            prop.upper.geometry, shaft_energy_j=e_u, mission_time_s=t_mis
        )
        thermal_lower = evaluate_mission_thermal(
            prop.lower.geometry, shaft_energy_j=e_l, mission_time_s=t_mis
        )
        meets_thermal = thermal_upper.meets_thermal and thermal_lower.meets_thermal

    return MissionSizingResult(
        mission=m,
        budget=budget,
        coaxial=coax,
        energy=energy,
        propulsion=prop,
        structure=structure,
        disk_loading_nm2=float(disk_loading_nm2),
        tip_speed_mps=float(tip_speed_mps),
        tip_mach=float(tip_speed_mps / 340.0),
        battery_energy_kg=float(b_energy),
        battery_power_kg=float(b_power),
        aircraft_limit_lb=55.0,
        meets_aircraft_limit=meets_limit,
        meets_payload_ratio=bool(meets_ratio),
        meets_time_limit=energy.within_time_limit,
        meets_structure=meets_structure,
        meets_thermal=meets_thermal,
        feasible=bool(
            meets_structure
            and meets_limit
            and energy.within_time_limit
            and meets_ratio
            and meets_thermal
        ),
        cooling=afpm_cooling,
        thermal_upper=thermal_upper,
        thermal_lower=thermal_lower,
    )


def format_mission_report(res: MissionSizingResult) -> str:
    b = res.budget
    c = res.coaxial
    e = res.energy
    p = res.propulsion
    s = res.structure
    m = res.mission
    ok = lambda flag: "OK" if flag else "FAIL"

    lines = [
        "=== DARPA Lift 2:1 refined sizing ===",
        f"Feasible:             {ok(res.feasible)}",
        f"Cooling mode:         {res.cooling.value}  "
        f"[thermal {ok(res.meets_thermal)}]",
        f"Payload:              {b.payload_kg:.2f} kg ({kg_to_lb(b.payload_kg):.1f} lb)",
        f"Aircraft:             {b.aircraft_kg:.2f} kg ({kg_to_lb(b.aircraft_kg):.1f} lb)  "
        f"limit <{res.aircraft_limit_lb:.0f} lb  [{ok(res.meets_aircraft_limit)}]",
        f"Payload/aircraft:     {b.payload_ratio:.2f}  [{ok(res.meets_payload_ratio)}]",
        f"Loaded AUW:           {b.all_up_kg:.2f} kg ({kg_to_lb(b.all_up_kg):.1f} lb)",
        "",
        "--- Mass breakdown ---",
        f"  battery:            {b.battery_kg:.2f} kg ({kg_to_lb(b.battery_kg):.1f} lb)  "
        f"[energy {res.battery_energy_kg:.2f} / power {res.battery_power_kg:.2f}]",
        f"  propulsion:         {b.propulsion_kg:.2f} kg ({kg_to_lb(b.propulsion_kg):.1f} lb)  "
        f"[AFPM {p.tier.value}, {p.upper.continuous_nm_per_kg:.0f} Nm/kg]",
        f"    packaging:        {'shared OD' if p.shared_od else 'independent OD'}, "
        f"{p.dc_bus_v:.0f} V DC bus",
        f"    motors U/L:       {p.upper.mass_kg:.2f} / {p.lower.mass_kg:.2f} kg",
        f"    ESCs:             {p.esc_mass_kg:.2f} kg",
    ]
    if res.cooling == AfpmCooling.OIL_CONTINUOUS:
        lines.append(
            f"    oil loop:          {OIL_LOOP_MASS_KG:.2f} kg "
            f"({kg_to_lb(OIL_LOOP_MASS_KG):.1f} lb)  [booked in propulsion]"
        )
    lines.extend(
        [
        f"  avionics:           {b.avionics_kg:.2f} kg",
        f"  structure req'd:    {b.structure_required_kg:.2f} kg "
        f"({kg_to_lb(b.structure_required_kg):.1f} lb)  [{ok(res.meets_structure)}]",
        f"    blades:           {s.blades_kg:.2f} kg",
        f"    hubs:             {s.hubs_kg:.2f} kg",
        f"    mast/driveline:   {s.mast_driveline_kg:.2f} kg",
        f"    frame:            {s.frame_kg:.2f} kg",
        f"    gear/attach:      {s.landing_gear_attach_kg:.2f} kg",
        f"    contingency:      ×{s.contingency_factor:.2f}",
        f"  structure margin:   {b.structure_margin_kg:.2f} kg "
        f"({kg_to_lb(b.structure_margin_kg):.1f} lb)",
        "",
        "--- Mission ---",
        f"  course:             {m.loaded_nmi:.0f}+{m.unloaded_nmi:.0f} nmi @ "
        f"{m.cruise_alt_ft:.0f} ft, ≤{m.time_limit_min:.0f} min",
        f"  design cruise:      {e.cruise_speed_kt:.1f} kt",
        f"  mission time:       {e.mission_time_min:.1f} min  [{ok(res.meets_time_limit)}]",
        f"  cruise P loaded:    {e.cruise_power_loaded_w/1000:.2f} kW  "
        f"({e.cruise_ratio_loaded:.2f}× weight-hover)",
        f"  elec energy:        {e.elec_energy_wh:.0f} Wh   "
        f"peak shaft {e.peak_shaft_power_w/1000:.2f} kW",
        "",
        "--- Rotor / drive ---",
        f"  radius:             {c.radius_m:.3f} m  (diam {2*c.radius_m:.3f} m)",
        f"  disk loading:       {res.disk_loading_nm2:.1f} N/m² per rotor",
        f"  tip speed:          {res.tip_speed_mps:.1f} m/s  (M={res.tip_mach:.2f})",
        f"  RPM:                {c.rpm:.0f}",
        f"  κ / FM:             {c.interference_factor:.3f} / {c.figure_of_merit:.2f}",
        f"  hover shaft:    {c.shaft_power_total_w/1000:.2f} kW  "
        f"(U/L {c.shaft_power_upper_w/1000:.2f}/{c.shaft_power_lower_w/1000:.2f})",
        f"  hover torque U/L:   {c.torque_upper_nm:.1f} / {c.torque_lower_nm:.1f} N·m",
        ]
    )
    if p.upper.geometry is not None and p.lower.geometry is not None:
        eu = estimate_electrical(p.upper.geometry, dc_bus_v=p.dc_bus_v)
        el = estimate_electrical(p.lower.geometry, dc_bus_v=p.dc_bus_v)
        lines.extend(
            [
                "",
                "--- AFPM geometry ---",
                format_afpm_report(
                    p.upper.geometry,
                    name="Upper motor",
                    thermal=res.thermal_upper,
                ),
                f"  Electrical @{p.dc_bus_v:.0f}V: N={eu.turns_per_phase}, "
                f"Iph={eu.phase_current_rms_a:.1f} Arms, "
                f"wire={eu.wire_area_mm2:.2f} mm²",
                "",
                format_afpm_report(
                    p.lower.geometry,
                    name="Lower motor",
                    thermal=res.thermal_lower,
                ),
                f"  Electrical @{p.dc_bus_v:.0f}V: N={el.turns_per_phase}, "
                f"Iph={el.phase_current_rms_a:.1f} Arms, "
                f"wire={el.wire_area_mm2:.2f} mm²",
            ]
        )
    if not res.meets_structure:
        lines.append(
            "\n*** INFEASIBLE: required structure + batt + prop exceeds aircraft cap ***"
        )
    return "\n".join(lines)
