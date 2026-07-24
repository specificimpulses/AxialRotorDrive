"""Coaxial hover blade design pass (BEM validation of the sizing).

Designs a common CFRP blade planform for both rotors of the coax pair,
with different built-in (fixed) pitch upper vs lower, and finds the
yaw-trimmed hover state:

  - TRIM REQUIRES EQUAL TORQUE (net yaw moment = 0), not equal thrust.
    The thrust split then shifts toward the upper rotor because the lower
    works in the upper's accelerated wake.
  - The lower rotor sees the upper wake as an external axial inflow
    (climb-form BEM) over the contracted wake radius.

Validation metric vs the mission sizing: the sizing books hover shaft
power as P = κ_int · P_ideal_separate / FM. The BEM pass must deliver
P_BEM_total / P_ideal_separate ≤ κ_int / FM for the assumptions to hold.

Blade mass is built up structurally (spar caps sized by root bending,
CFRP skins + core over planform, root fitting) rather than by disk-area
scaling, and compared against the StructureModel budget.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import pi, sqrt

import numpy as np
from scipy.optimize import brentq

from .bem import BEMHoverResult, BladeGeometry, bem_hover
from .units import RHO_SL

# --- CFRP fixed-pitch blade construction (standard wet-layup / prepreg) ---
SKIN_AREAL_KG_M2 = 1.6  # 2× ~0.5 mm CFRP skins over planform
CORE_AREAL_KG_M2 = 0.45  # foam core, average over planform
SPAR_ALLOWABLE_PA = 300e6  # uni CFRP caps, ~2.7 SF on ultimate
SPAR_RHO_KG_M3 = 1600.0
ROOT_FITTING_KG = 0.10  # grip bushings + bolts, per blade
BLADE_MISC_FACTOR = 1.20  # LE protection, paint, balance weights
LIFT_CENTROID_FRAC = 0.72  # lift centroid for root bending moment
GUST_LOAD_FACTOR = 2.0  # design bending = 2× hover blade lift

# Upper-rotor wake at the lower rotor plane (typical shaft spacing ~0.2 R):
# between vi (at-disk) and 2·vi (fully developed); contracted radius → ~0.78 R
WAKE_VELOCITY_FACTOR = 1.5
WAKE_RADIUS_FRAC = 0.78


@dataclass(frozen=True)
class BladeMassBreakdown:
    spar_kg: float
    skin_kg: float
    core_kg: float
    root_fitting_kg: float
    per_blade_kg: float
    per_rotor_kg: float
    aircraft_total_kg: float  # both rotors
    root_bending_design_nm: float
    planform_area_m2: float  # one blade


@dataclass(frozen=True)
class CoaxialBladePass:
    """Trimmed coaxial hover state with a common designed blade."""

    geometry_upper: BladeGeometry
    geometry_lower: BladeGeometry
    rpm: float
    pitch_upper_deg: float  # built-in collective at tip (fixed pitch)
    pitch_lower_deg: float
    bem_upper: BEMHoverResult
    bem_lower: BEMHoverResult
    thrust_total_n: float
    thrust_split_upper: float
    torque_upper_nm: float
    torque_lower_nm: float
    trim_torque_nm: float
    power_total_w: float
    p_ideal_separate_w: float
    power_ratio_bem: float  # P_BEM / P_ideal_separate
    power_ratio_budget: float  # κ_int / FM from the sizing
    meets_power_budget: bool
    solidity: float
    ct_upper: float
    ct_over_sigma_upper: float
    tip_mach: float
    mass: BladeMassBreakdown
    notes: tuple[str, ...]


def _p_ideal_separate(
    t_upper_n: float, t_lower_n: float, radius_m: float, rho: float
) -> float:
    area = pi * radius_m**2
    return t_upper_n * sqrt(t_upper_n / (2.0 * rho * area)) + t_lower_n * sqrt(
        t_lower_n / (2.0 * rho * area)
    )


def _blade_planform(geom: BladeGeometry) -> float:
    span = geom.radius_m * (1.0 - geom.root_cutout)
    return 0.5 * (geom.chord_root_m + geom.chord_tip_m) * span


def blade_structural_mass(
    geom: BladeGeometry,
    thrust_per_blade_n: float,
    n_rotors: int = 2,
) -> BladeMassBreakdown:
    """Spar sized by design root bending; skins/core by planform area."""
    m_root = (
        GUST_LOAD_FACTOR
        * thrust_per_blade_n
        * LIFT_CENTROID_FRAC
        * geom.radius_m
    )
    section_depth = 0.12 * geom.chord_root_m  # airfoil t/c ~12%
    cap_area_m2 = m_root / (SPAR_ALLOWABLE_PA * max(section_depth, 1e-4))
    # Two caps, tapering with the moment distribution (~½ average)
    spar_vol = 2.0 * cap_area_m2 * geom.radius_m * 0.5
    spar = spar_vol * SPAR_RHO_KG_M3

    s_plan = _blade_planform(geom)
    skin = SKIN_AREAL_KG_M2 * s_plan
    core = CORE_AREAL_KG_M2 * s_plan

    per_blade = BLADE_MISC_FACTOR * (spar + skin + core) + ROOT_FITTING_KG
    per_rotor = per_blade * geom.n_blades
    return BladeMassBreakdown(
        spar_kg=float(spar),
        skin_kg=float(skin),
        core_kg=float(core),
        root_fitting_kg=ROOT_FITTING_KG,
        per_blade_kg=float(per_blade),
        per_rotor_kg=float(per_rotor),
        aircraft_total_kg=float(per_rotor * n_rotors),
        root_bending_design_nm=float(m_root),
        planform_area_m2=float(s_plan),
    )


def _base_geometry(
    radius_m: float,
    tip_speed_mps: float,
    thrust_rotor_n: float,
    *,
    n_blades: int,
    ct_over_sigma: float,
    taper: float,
    rho: float,
) -> BladeGeometry:
    """Common planform sized from blade loading CT/σ at the design rotor."""
    area = pi * radius_m**2
    ct = thrust_rotor_n / (rho * area * tip_speed_mps**2)
    sigma = ct / ct_over_sigma
    c_mean = sigma * pi * radius_m / n_blades
    c_tip = 2.0 * c_mean / (1.0 + taper)
    c_root = taper * c_tip
    return BladeGeometry(
        radius_m=radius_m,
        n_blades=n_blades,
        root_cutout=0.15,
        chord_root_m=c_root,
        chord_tip_m=c_tip,
        twist_root_deg=18.0,  # placeholder; collective solved below
        twist_tip_deg=6.0,
        cd0=0.011,
        cd_k=0.010,  # quadratic polar, Re ~7e5 low-Re airfoil
        alpha0_deg=-2.0,
        twist_hyperbolic=True,
    )


def _with_pitch(geom: BladeGeometry, tip_pitch_deg: float) -> BladeGeometry:
    """Set built-in pitch: tip collective + fixed 12° hyperbolic washout."""
    return replace(
        geom,
        twist_tip_deg=tip_pitch_deg,
        twist_root_deg=tip_pitch_deg + 12.0,
    )


def _solve_pitch_for_thrust(
    geom: BladeGeometry,
    rpm: float,
    thrust_n: float,
    *,
    rho: float,
    v_ext: float = 0.0,
) -> float:
    def err(pitch: float) -> float:
        res = bem_hover(
            _with_pitch(geom, pitch),
            rpm,
            rho=rho,
            axial_inflow_mps=v_ext,
            axial_inflow_inner_frac=WAKE_RADIUS_FRAC if v_ext > 0 else 1.0,
        )
        return res.thrust_n - thrust_n

    return float(brentq(err, -2.0, 16.0, maxiter=60))


def _solve_pitch_for_torque(
    geom: BladeGeometry,
    rpm: float,
    torque_nm: float,
    *,
    rho: float,
    v_ext: float,
) -> float:
    def err(pitch: float) -> float:
        res = bem_hover(
            _with_pitch(geom, pitch),
            rpm,
            rho=rho,
            axial_inflow_mps=v_ext,
            axial_inflow_inner_frac=WAKE_RADIUS_FRAC,
        )
        return res.torque_nm - torque_nm

    return float(brentq(err, -2.0, 16.0, maxiter=60))


def design_coaxial_blades(
    total_thrust_n: float,
    radius_m: float,
    rpm: float,
    *,
    n_blades: int = 2,
    ct_over_sigma: float = 0.10,
    taper: float = 2.2,
    rho: float = RHO_SL,
    kappa_int_budget: float = 1.28,
    fm_budget: float = 0.72,
    speed_of_sound_mps: float = 340.3,
) -> CoaxialBladePass:
    """
    Design common-planform fixed-pitch blades and find the yaw-trimmed
    hover state (equal torques, total thrust met, both shafts at `rpm`).

    Iterates the thrust split: upper is pitched for its thrust share
    (isolated), lower is pitched for TORQUE EQUALITY inside the upper
    wake; the split updates until total thrust converges.
    """
    omega = rpm * 2.0 * pi / 60.0
    tip = omega * radius_m
    geom = _base_geometry(
        radius_m,
        tip,
        0.55 * total_thrust_n,
        n_blades=n_blades,
        ct_over_sigma=ct_over_sigma,
        taper=taper,
        rho=rho,
    )

    split = 0.55
    pitch_u = pitch_l = 8.0
    res_u = res_l = None
    for _ in range(12):
        t_u = split * total_thrust_n
        pitch_u = _solve_pitch_for_thrust(geom, rpm, t_u, rho=rho)
        res_u = bem_hover(_with_pitch(geom, pitch_u), rpm, rho=rho)
        area = pi * radius_m**2
        vi_u = sqrt(max(res_u.thrust_n, 1.0) / (2.0 * rho * area))
        v_wake = WAKE_VELOCITY_FACTOR * vi_u
        pitch_l = _solve_pitch_for_torque(
            geom, rpm, res_u.torque_nm, rho=rho, v_ext=v_wake
        )
        res_l = bem_hover(
            _with_pitch(geom, pitch_l),
            rpm,
            rho=rho,
            axial_inflow_mps=v_wake,
            axial_inflow_inner_frac=WAKE_RADIUS_FRAC,
        )
        t_total = res_u.thrust_n + res_l.thrust_n
        err = (t_total - total_thrust_n) / total_thrust_n
        if abs(err) < 2e-3:
            break
        # More total thrust needed → raise upper share (lower follows torque)
        split *= 1.0 - 0.5 * err
        split = float(np.clip(split, 0.45, 0.70))

    assert res_u is not None and res_l is not None
    p_total = res_u.power_w + res_l.power_w
    p_sep = _p_ideal_separate(res_u.thrust_n, res_l.thrust_n, radius_m, rho)
    ratio = p_total / p_sep if p_sep > 0 else 9.0
    budget = kappa_int_budget / fm_budget

    area = pi * radius_m**2
    ct_u = res_u.thrust_n / (rho * area * tip**2)
    sigma = geom.n_blades * 0.5 * (
        geom.chord_root_m + geom.chord_tip_m
    ) * (1.0 - geom.root_cutout) / (pi * radius_m)

    mass = blade_structural_mass(
        _with_pitch(geom, pitch_u),
        thrust_per_blade_n=max(res_u.thrust_n, res_l.thrust_n) / n_blades,
    )

    notes = (
        "Trim: equal rotor torques (net yaw = 0); thrust split "
        f"{res_u.thrust_n / (res_u.thrust_n + res_l.thrust_n):.2f} upper",
        "Common planform both rotors; fixed pitch differs "
        f"({pitch_u:.1f}° / {pitch_l:.1f}° at tip); RPM differential is "
        "the yaw control",
        f"Lower rotor wake model: {WAKE_VELOCITY_FACTOR:.1f}×vi over "
        f"{WAKE_RADIUS_FRAC:.2f} R (climb-form BEM)",
        "CFRP fixed-pitch blades: foam core, 2× CFRP skins, uni spar caps "
        "— wet layup in a 2-part mold (standard shop process)",
    )

    return CoaxialBladePass(
        geometry_upper=_with_pitch(geom, pitch_u),
        geometry_lower=_with_pitch(geom, pitch_l),
        rpm=float(rpm),
        pitch_upper_deg=float(pitch_u),
        pitch_lower_deg=float(pitch_l),
        bem_upper=res_u,
        bem_lower=res_l,
        thrust_total_n=float(res_u.thrust_n + res_l.thrust_n),
        thrust_split_upper=float(
            res_u.thrust_n / (res_u.thrust_n + res_l.thrust_n)
        ),
        torque_upper_nm=float(res_u.torque_nm),
        torque_lower_nm=float(res_l.torque_nm),
        trim_torque_nm=float(0.5 * (res_u.torque_nm + res_l.torque_nm)),
        power_total_w=float(p_total),
        p_ideal_separate_w=float(p_sep),
        power_ratio_bem=float(ratio),
        power_ratio_budget=float(budget),
        meets_power_budget=bool(ratio <= budget),
        solidity=float(sigma),
        ct_upper=float(ct_u),
        ct_over_sigma_upper=float(ct_u / sigma),
        tip_mach=float(tip / speed_of_sound_mps),
        mass=mass,
        notes=notes,
    )


def format_blade_report(
    bp: CoaxialBladePass,
    *,
    sizing_torque_upper_nm: float | None = None,
    sizing_torque_lower_nm: float | None = None,
    structure_blades_budget_kg: float | None = None,
) -> str:
    g = bp.geometry_upper
    ok = lambda f: "OK" if f else "CHECK"
    lines = [
        "=== Coaxial blade design pass (BEM) ===",
        f"Rotor: R={g.radius_m:.3f} m, {g.n_blades} blades/rotor, "
        f"{bp.rpm:.0f} rpm, tip M={bp.tip_mach:.2f}",
        f"Planform: chord {g.chord_root_m*1000:.1f} → {g.chord_tip_m*1000:.1f} mm "
        f"(taper {g.chord_root_m/g.chord_tip_m:.1f}:1), σ={bp.solidity:.4f}",
        f"Twist: hyperbolic washout 12°, tip pitch U/L "
        f"{bp.pitch_upper_deg:.1f}° / {bp.pitch_lower_deg:.1f}° (fixed)",
        f"Blade loading: CT={bp.ct_upper:.5f}, CT/σ={bp.ct_over_sigma_upper:.3f}",
        "",
        "--- Trimmed hover (equal torque = yaw trim) ---",
        f"{'':<24} {'Upper':>10} {'Lower':>10}",
        f"{'Thrust (N)':<24} {bp.bem_upper.thrust_n:>10.1f} "
        f"{bp.bem_lower.thrust_n:>10.1f}",
        f"{'Torque (N·m)':<24} {bp.torque_upper_nm:>10.1f} "
        f"{bp.torque_lower_nm:>10.1f}",
        f"{'Shaft power (kW)':<24} {bp.bem_upper.power_w/1000:>10.2f} "
        f"{bp.bem_lower.power_w/1000:>10.2f}",
        f"Thrust split upper:     {bp.thrust_split_upper:.2f}",
        f"Total power:            {bp.power_total_w/1000:.2f} kW",
        "",
        "--- Validation vs mission sizing ---",
        f"P_BEM / P_ideal_sep:    {bp.power_ratio_bem:.3f}",
        f"Budget κ/FM:            {bp.power_ratio_budget:.3f}  "
        f"[{ok(bp.meets_power_budget)}]",
    ]
    if sizing_torque_upper_nm and sizing_torque_lower_nm:
        lines.extend(
            [
                "",
                "--- Motor torque check ---",
                f"Sizing (κ/FM model):    {sizing_torque_upper_nm:.1f} / "
                f"{sizing_torque_lower_nm:.1f} N·m U/L (equal-torque trim)",
                f"BEM trim:               {bp.trim_torque_nm:.1f} N·m each",
                "→ both motors see the same continuous torque; the "
                "shared-OD twin is genuinely identical.",
            ]
        )
    m = bp.mass
    lines.extend(
        [
            "",
            "--- Blade mass (structural build-up) ---",
            f"Spar / skin / core:     {m.spar_kg*1000:.0f} / {m.skin_kg*1000:.0f} / "
            f"{m.core_kg*1000:.0f} g",
            f"Per blade / per rotor:  {m.per_blade_kg:.3f} / {m.per_rotor_kg:.3f} kg",
            f"Aircraft total:         {m.aircraft_total_kg:.2f} kg  "
            f"(design root bending {m.root_bending_design_nm:.0f} N·m @ "
            f"{GUST_LOAD_FACTOR:.0f}g)",
        ]
    )
    if structure_blades_budget_kg:
        delta = structure_blades_budget_kg - m.aircraft_total_kg
        lines.append(
            f"Structure budget:       {structure_blades_budget_kg:.2f} kg  "
            f"(Δ = {delta:+.2f} kg available)"
        )
    lines.append("")
    lines.append("Notes:")
    for n in bp.notes:
        lines.append(f"  • {n}")
    return "\n".join(lines)
