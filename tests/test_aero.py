"""Unit tests for rotor aero and DARPA Lift sizing."""

from __future__ import annotations

import numpy as np
import pytest

from axial_rotor_drive.afpm import AfpmTier, estimate_twin_propulsion
from axial_rotor_drive.afpm_geometry import (
    AfpmCooling,
    AfpmTopology,
    TIER_LOADING,
    evaluate_mission_thermal,
    loading_for,
    outer_diameter_for_torque,
    size_afpm_geometry,
)
from axial_rotor_drive.bem import BladeGeometry, bem_hover, rpm_for_thrust
from axial_rotor_drive.coaxial import coaxial_hover, coaxial_interference_factor
from axial_rotor_drive.cruise import coaxial_cruise_power, glauert_induced_velocity
from axial_rotor_drive.darpa_lift import (
    AIRCRAFT_MAX_LB,
    PAYLOAD_QUALIFY_LB,
    DarpaLiftMission,
    mission_energy,
)
from axial_rotor_drive.momentum import ideal_induced_power, momentum_hover
from axial_rotor_drive.sizing import size_darpa_lift
from axial_rotor_drive.structure import StructureModel
from axial_rotor_drive.trades import best_trade, sweep_2to1
from axial_rotor_drive.units import G0, lb_to_kg


def test_momentum_scales_with_disk_loading():
    t = 1000.0
    soft = momentum_hover(t, radius_m=1.5, figure_of_merit=0.7)
    hard = momentum_hover(t, radius_m=0.8, figure_of_merit=0.7)
    assert hard.total_power_w > soft.total_power_w
    assert soft.ideal_induced_power_w == pytest.approx(
        ideal_induced_power(t, soft.area_m2)
    )


def test_coaxial_interference_equal_split():
    k = coaxial_interference_factor(0.5)
    assert 1.2 < k < 1.4


def test_coaxial_power_above_separated_disks():
    res = coaxial_hover(2000.0, 1.0, tip_speed_mps=150.0, figure_of_merit=0.7)
    assert res.ideal_power_with_interference_w > res.ideal_power_no_interference_w
    assert res.torque_upper_nm > 0 and res.torque_lower_nm > 0


def test_glauert_reduces_induced_with_speed():
    vh = 7.0
    assert glauert_induced_velocity(vh, 0.0) == pytest.approx(vh)
    assert glauert_induced_velocity(vh, 10.0) < vh


def test_cruise_below_hover_at_moderate_speed():
    hover_p = 10000.0
    cruise = coaxial_cruise_power(
        total_thrust_n=800.0,
        radius_m=1.1,
        tip_speed_mps=145.0,
        velocity_mps=8.0,
        hover_shaft_power_w=hover_p,
    )
    assert cruise.total_shaft_power_w < hover_p
    assert cruise.power_ratio_to_hover < 1.0


def test_darpa_mission_defaults():
    m = DarpaLiftMission()
    assert m.payload_lb == PAYLOAD_QUALIFY_LB
    assert m.aircraft_lb == AIRCRAFT_MAX_LB
    assert m.payload_ratio == pytest.approx(110.0 / 54.9, rel=1e-6)
    assert m.qualifies_ratio()
    assert m.cruise_speed_mps > m.min_speed_for_limit_mps


def test_mission_energy_within_limit():
    m = DarpaLiftMission()
    hover_t = m.loaded_mass_kg * G0 * m.hover_margin
    e = mission_energy(
        m,
        hover_shaft_power_loaded_w=11000.0,
        hover_thrust_loaded_n=hover_t,
        radius_m=1.15,
        tip_speed_mps=145.0,
    )
    assert e.within_time_limit
    assert e.elec_energy_wh > e.shaft_energy_wh
    assert e.cruise_power_loaded_w > 0


def test_structure_scales_with_radius():
    model = StructureModel()
    small = model.estimate(
        radius_m=0.8, torque_upper_nm=30, torque_lower_nm=45, hover_thrust_n=800
    )
    large = model.estimate(
        radius_m=1.4, torque_upper_nm=30, torque_lower_nm=45, hover_thrust_n=800
    )
    assert large.required_kg > small.required_kg


def test_afpm_advanced_lighter_than_production():
    prod = estimate_twin_propulsion(40, 60, tier=AfpmTier.PRODUCTION)
    adv = estimate_twin_propulsion(40, 60, tier=AfpmTier.ADVANCED)
    assert adv.motors_kg < prod.motors_kg


def test_afpm_geometry_scales_with_torque():
    small = size_afpm_geometry(20.0, 1500.0, tier=AfpmTier.ADVANCED)
    large = size_afpm_geometry(40.0, 1500.0, tier=AfpmTier.ADVANCED)
    assert large.outer_diameter_m > small.outer_diameter_m
    assert large.total_mass_kg > small.total_mass_kg
    # T ∝ D³
    ratio = large.outer_diameter_m / small.outer_diameter_m
    assert ratio == pytest.approx(2.0 ** (1.0 / 3.0), rel=0.02)


def test_afpm_geometry_diameter_equation():
    load = TIER_LOADING[AfpmTier.ADVANCED]
    d = outer_diameter_for_torque(40.6, load, AfpmTopology.DUAL_ROTOR)
    assert 0.12 < d < 0.40


def test_afpm_geometry_lower_motor_2to1():
    # Refined baseline lower rotor ~40.6 Nm @ 1523 rpm, air short-duty
    g = size_afpm_geometry(
        40.6, 1523.0, tier=AfpmTier.ADVANCED, cooling=AfpmCooling.AIR_SHORT_DUTY
    )
    assert g.meets_freq
    assert g.cooling == AfpmCooling.AIR_SHORT_DUTY
    assert g.n_poles >= 8
    assert g.current_density_a_per_mm2 <= 12.0
    assert g.axial_length_m < 0.10


def test_air_short_duty_heavier_than_oil():
    oil = size_afpm_geometry(
        40.6, 1523.0, tier=AfpmTier.ADVANCED, cooling=AfpmCooling.OIL_CONTINUOUS
    )
    air = size_afpm_geometry(
        40.6, 1523.0, tier=AfpmTier.ADVANCED, cooling=AfpmCooling.AIR_SHORT_DUTY
    )
    assert air.total_mass_kg > oil.total_mass_kg
    assert air.outer_diameter_m > oil.outer_diameter_m


def test_afpm_electrical_and_lambda():
    from axial_rotor_drive.afpm_detail import (
        best_diameter_ratio,
        estimate_electrical,
        size_shared_od_pair,
        sweep_diameter_ratio,
    )

    g = size_afpm_geometry(
        40.6, 1523.0, tier=AfpmTier.ADVANCED, cooling=AfpmCooling.AIR_SHORT_DUTY
    )
    elec = estimate_electrical(g, dc_bus_v=400.0)
    assert elec.turns_per_phase >= 1
    assert elec.phase_current_rms_a > 0
    assert elec.meets_voltage

    trades = sweep_diameter_ratio(40.6, 1523.0)
    best = best_diameter_ratio(trades)
    assert 0.55 <= best.diameter_ratio <= 0.75

    u, l = size_shared_od_pair(26.0, 40.6, 1523.0)
    assert abs(u.outer_diameter_m - l.outer_diameter_m) < 0.005
    assert u.electric_loading_a_per_m < l.electric_loading_a_per_m


def test_darpa_sizing_includes_geometry():
    res = size_darpa_lift(
        afpm_tier=AfpmTier.ADVANCED,
        afpm_cooling=AfpmCooling.AIR_SHORT_DUTY,
        use_afpm_geometry=True,
    )
    assert res.propulsion.upper.geometry is not None
    assert res.propulsion.lower.geometry is not None
    assert res.cooling == AfpmCooling.AIR_SHORT_DUTY
    assert res.meets_thermal
    assert res.propulsion.shared_od is True
    assert res.propulsion.dc_bus_v == 200.0
    # Shared OD: upper and lower match
    assert abs(
        res.propulsion.lower.geometry.outer_diameter_m
        - res.propulsion.upper.geometry.outer_diameter_m
    ) < 0.005


def test_darpa_sizing_2_to_1_honest_gap():
    """
    With reconciled motor physics, BEM blade pass, and λ=0.74 freeze for
    the rotating pitch-web track, the ADVANCED air-short-duty baseline
    still does NOT close 2:1 under the 55 lb cap. Honest gap ~1.7 kg
    negative structure margin, ratio ~1.88.
    """
    res = size_darpa_lift(
        afpm_tier=AfpmTier.ADVANCED, afpm_cooling=AfpmCooling.AIR_SHORT_DUTY
    )
    assert res.budget.payload_kg == pytest.approx(lb_to_kg(110.0))
    assert res.meets_time_limit
    assert res.coaxial.radius_m > 0.8
    assert res.structure.required_kg > 0
    assert res.meets_thermal
    assert not res.feasible
    assert -3.5 < res.budget.structure_margin_kg < -1.0
    ratio = res.budget.payload_kg / res.budget.aircraft_kg
    assert 1.7 < ratio < 1.95
    # Yaw trim: both motors carry the same continuous torque
    assert res.coaxial.torque_upper_nm == pytest.approx(
        res.coaxial.torque_lower_nm
    )
    # Pitch-actuator freeze: λ = 0.74 on both identical motors
    assert res.propulsion.lower.geometry is not None
    assert res.propulsion.lower.geometry.diameter_ratio == pytest.approx(0.74)
    assert res.propulsion.upper.geometry.diameter_ratio == pytest.approx(0.74)


def test_blade_pass_validates_sizing_power_budget():
    """
    BEM blade design at the mission design point must deliver total hover
    power within the sizing envelope P ≤ (κ/FM)·P_ideal_separate, with a
    yaw-trimmed state (equal torques) and blades under the mass budget.
    """
    from axial_rotor_drive.blade_design import design_coaxial_blades

    res = size_darpa_lift(
        afpm_tier=AfpmTier.ADVANCED, afpm_cooling=AfpmCooling.AIR_SHORT_DUTY
    )
    c = res.coaxial
    bp = design_coaxial_blades(
        c.total_thrust_n,
        c.radius_m,
        c.rpm,
        kappa_int_budget=c.interference_factor,
        fm_budget=c.figure_of_merit,
    )
    assert bp.meets_power_budget
    assert bp.torque_upper_nm == pytest.approx(bp.torque_lower_nm, rel=0.01)
    # thrust shifts to the upper rotor at equal torque
    assert 0.52 < bp.thrust_split_upper < 0.62
    # total thrust met at trim
    assert bp.thrust_total_n == pytest.approx(c.total_thrust_n, rel=0.01)
    # stall/gust margin on blade loading
    assert bp.ct_over_sigma_upper < 0.14
    # blade mass under the structure budget
    assert bp.mass.aircraft_total_kg < res.structure.blades_kg
    # BEM trim torque consistent with what the motors were sized for
    assert bp.trim_torque_nm < 1.05 * c.torque_lower_nm


def test_bem_wake_inflow_reduces_thrust():
    """External axial inflow (upper wake) must unload the lower rotor."""
    from axial_rotor_drive.bem import BladeGeometry, bem_hover

    geom = BladeGeometry(radius_m=1.0, n_blades=2)
    free = bem_hover(geom, 1500.0)
    waked = bem_hover(
        geom, 1500.0, axial_inflow_mps=8.0, axial_inflow_inner_frac=0.78
    )
    assert waked.thrust_n < free.thrust_n
    assert waked.torque_nm > 0


def test_mass_model_reconciles_with_detailed_design():
    """Analytic mass model must agree with the part-by-part build-up."""
    from axial_rotor_drive.afpm_detail import size_shared_od_pair
    from axial_rotor_drive.afpm_layout import build_twin_layouts
    from axial_rotor_drive.afpm_rotor_flange import design_twin_rotor_flanges
    from axial_rotor_drive.afpm_stator_coil import design_twin_stator_coils

    u, l = size_shared_od_pair(26.0, 40.6, 1523.0)
    layouts = build_twin_layouts(u, l, dc_bus_v=200.0)
    _, lo = design_twin_stator_coils(*layouts)
    _, rf = design_twin_rotor_flanges(*layouts)

    detailed_cu = lo.coil_copper_mass_kg * lo.n_segments
    assert detailed_cu == pytest.approx(l.copper_mass_kg, rel=0.25)

    detailed_active = (
        lo.full_stator_mass_kg + rf.two_disk_rotor_mass_kg + rf.hub_mass_kg
    )
    assert detailed_active == pytest.approx(l.active_mass_kg, rel=0.15)


def test_afpm_physical_layout():
    from axial_rotor_drive.afpm_detail import size_shared_od_pair
    from axial_rotor_drive.afpm_layout import build_twin_layouts, format_layout_report

    u, l = size_shared_od_pair(26.0, 40.6, 1523.0)
    up, lo = build_twin_layouts(u, l, dc_bus_v=200.0)
    assert up.radial.od_active == lo.radial.od_active
    assert lo.stator.n_segments == 36
    assert lo.rotor.n_poles == 30
    assert lo.axial.total_package > lo.axial.active_stack
    assert lo.stator.turns_per_coil >= 1
    assert lo.electrical.phase_current_rms_a < 35.0
    text = format_layout_report(up, lo)
    assert "CAD dimension table" in text
    assert "Through bore" in text


def test_stator_coil_design():
    from axial_rotor_drive.afpm_detail import size_shared_od_pair
    from axial_rotor_drive.afpm_layout import build_twin_layouts
    from axial_rotor_drive.afpm_stator_coil import (
        design_twin_stator_coils,
        format_stator_coil_report,
    )

    u, l = size_shared_od_pair(26.0, 40.6, 1523.0)
    layouts = build_twin_layouts(u, l, dc_bus_v=200.0)
    up, lo = design_twin_stator_coils(*layouts)
    assert 20 <= lo.coil.turns <= 40
    assert lo.coil.fits_window
    assert lo.coil.copper_fill_factor < 0.58
    assert lo.segment.mass_kg > 0
    assert "AWG" in format_stator_coil_report(up, lo)


def test_rotor_flange_design():
    from axial_rotor_drive.afpm_detail import size_shared_od_pair
    from axial_rotor_drive.afpm_layout import build_twin_layouts
    from axial_rotor_drive.afpm_rotor_flange import (
        design_twin_rotor_flanges,
        format_rotor_flange_report,
    )

    u, l = size_shared_od_pair(26.0, 40.6, 1523.0)
    layouts = build_twin_layouts(u, l, dc_bus_v=200.0)
    up, lo = design_twin_rotor_flanges(*layouts)
    assert lo.disk.magnet.n_per_disk == 30
    assert lo.n_disks == 2
    assert lo.disk.retention.retention_ok
    assert lo.mast_carrier.n_bolts == 6
    assert lo.mast_carrier.bolt == "M4"
    assert lo.mast_carrier.torque_margin >= 1.5
    assert lo.hub.prop_pcd_mm > lo.hub.od_mm
    assert lo.hub.prop_flange_od_mm > lo.hub.prop_pcd_mm
    assert lo.rotating_mass_kg < 1.7
    text = format_rotor_flange_report(up, lo)
    assert "Magnet sector" in text
    assert "Mast carrier" in text


def test_export_step_assembly(tmp_path):
    import pytest

    pytest.importorskip("cadquery")
    try:
        import OCP  # noqa: F401
    except ImportError:
        pytest.skip("OCP not installed")

    from axial_rotor_drive.afpm_cad_step import export_afpm_onshape_pack
    from axial_rotor_drive.afpm_detail import size_shared_od_pair
    from axial_rotor_drive.afpm_layout import build_twin_layouts
    from axial_rotor_drive.afpm_rotor_flange import design_rotor_flange

    _u, l = size_shared_od_pair(26.0, 40.6, 1523.0)
    _up, lo = build_twin_layouts(_u, l, dc_bus_v=200.0)
    paths = export_afpm_onshape_pack(
        tmp_path / "afpm_lower.step",
        lo,
        design_rotor_flange(lo),
        include_all_magnets=False,
        include_all_segments=False,
    )
    assert paths["stationary"].exists()
    assert paths["rotating"].exists()
    assert paths["full"].exists()
    # Fused kinematic solids should be single-product STEPs
    stat = paths["stationary"].read_text(errors="ignore")
    assert stat.count("PRODUCT('") <= 3  # one solid (+ wrappers)
    assert "ISO-10303" in paths["full"].read_text(errors="ignore")
    assert "Revolute" in paths["notes"].read_text()


def test_trade_finds_point():
    points = sweep_2to1(
        disk_loadings=[90.0, 110.0],
        tip_speeds=[140.0, 150.0],
        design_times_min=[18.0],
    )
    best = best_trade(points)
    assert best.result.coaxial.radius_m > 0


def test_bem_produces_thrust():
    geom = BladeGeometry(
        radius_m=1.2,
        n_blades=3,
        chord_root_m=0.12,
        chord_tip_m=0.06,
        twist_root_deg=18.0,
        twist_tip_deg=8.0,
    )
    out = bem_hover(geom, rpm=800.0)
    assert out.thrust_n > 50.0
    assert 0.3 < out.figure_of_merit_vs_ideal < 0.95


def test_bem_rpm_for_thrust():
    geom = BladeGeometry(radius_m=1.0, n_blades=3, chord_root_m=0.1, chord_tip_m=0.05)
    target = 400.0
    out = rpm_for_thrust(geom, target, rpm_min=300, rpm_max=2500)
    assert out.thrust_n == pytest.approx(target, rel=0.02)
