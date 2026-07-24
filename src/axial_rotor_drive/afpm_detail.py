"""Detailed AFPM geometry: electrical terminals, λ trades, shared-OD twins."""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import pi, sqrt

import numpy as np

from .afpm_geometry import (
    AfpmCooling,
    AfpmGeometry,
    AfpmLoading,
    AfpmTier,
    AfpmTopology,
    loading_for,
    size_afpm_geometry,
    torque_coefficient,
)


@dataclass(frozen=True)
class AfpmElectrical:
    """First-cut winding / inverter interface for a sized AFPM."""

    dc_bus_v: float
    turns_per_phase: int
    flux_per_pole_wb: float
    ke_v_per_rad_s: float  # line-neutral peak / mech rad/s (approx)
    phase_back_emf_peak_v: float
    line_line_rms_v: float
    iq_rms_a: float
    phase_current_rms_a: float
    current_density_check_a_per_mm2: float
    slot_pitch_od_mm: float
    magnet_arc_od_mm: float
    wire_area_mm2: float
    parallel_paths: int
    meets_voltage: bool
    meets_current_density: bool


@dataclass(frozen=True)
class DiameterRatioTrade:
    diameter_ratio: float
    outer_diameter_m: float
    inner_diameter_m: float
    radial_build_m: float
    total_mass_kg: float
    axial_length_m: float
    continuous_nm_per_kg: float
    n_poles: int
    elec_freq_hz: float


def sweep_diameter_ratio(
    continuous_torque_nm: float,
    rpm: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
    ratios: list[float] | None = None,
) -> list[DiameterRatioTrade]:
    """Trade Din/Dout (practical band ~0.58–0.75; Campbell torque-density ~0.58)."""
    ratios = ratios or [round(x, 2) for x in np.arange(0.58, 0.76, 0.01)]
    base = loading_for(tier, cooling)
    out: list[DiameterRatioTrade] = []
    for lam in ratios:
        load = replace(base, diameter_ratio=float(lam))
        g = size_afpm_geometry(
            continuous_torque_nm, rpm, tier=tier, cooling=cooling, loading=load
        )
        out.append(
            DiameterRatioTrade(
                diameter_ratio=float(lam),
                outer_diameter_m=g.outer_diameter_m,
                inner_diameter_m=g.inner_diameter_m,
                radial_build_m=0.5 * (g.outer_diameter_m - g.inner_diameter_m),
                total_mass_kg=g.total_mass_kg,
                axial_length_m=g.axial_length_m,
                continuous_nm_per_kg=g.continuous_nm_per_kg,
                n_poles=g.n_poles,
                elec_freq_hz=g.elec_freq_hz,
            )
        )
    return out


def best_diameter_ratio(trades: list[DiameterRatioTrade]) -> DiameterRatioTrade:
    """Prefer highest continuous N·m/kg in the practical λ band."""
    band = [t for t in trades if 0.58 <= t.diameter_ratio <= 0.75]
    pool = band if band else trades
    return max(pool, key=lambda t: t.continuous_nm_per_kg)


def estimate_electrical(
    geom: AfpmGeometry,
    *,
    dc_bus_v: float = 200.0,
    voltage_utilization: float = 0.90,
    parallel_paths: int = 1,
    magnet_cover: float = 0.75,
) -> AfpmElectrical:
    """
    PMSM-style terminal estimate from geometry.

    Flux/pole (one NS path through yokeless stator):
        Φ = B_avg * π (Ro² − Ri²) / n_poles
    Choose series turns so peak phase EMF at rated rpm fits the DC bus
    (SVPWM ≈ V_ph_peak ≤ V_dc / √3 * utilization).
    Torque with Id=0: T ≈ (3/2) * pole_pairs * (N kw Φ) * Iq
    """
    ro = 0.5 * geom.outer_diameter_m
    ri = 0.5 * geom.inner_diameter_m
    p = geom.n_pole_pairs
    n_poles = geom.n_poles
    phi = geom.b_avg_t * pi * (ro**2 - ri**2) / n_poles
    omega = geom.rpm * 2.0 * pi / 60.0
    kw = 0.95

    v_ph_allow = (dc_bus_v / sqrt(3.0)) * voltage_utilization
    # E_peak ≈ p * ω * N * kw * Φ
    n_float = v_ph_allow / (p * omega * kw * phi) if phi > 0 else 1.0
    n_turns = max(1, int(round(n_float / parallel_paths) * parallel_paths))
    n_series = n_turns // parallel_paths

    lam = n_series * kw * phi
    ke = p * lam  # V_peak / (mech rad/s) phase
    e_peak = ke * omega
    e_ll_rms = e_peak * sqrt(3.0) / sqrt(2.0)

    # T = 1.5 * p * λ * Iq  => Iq = T / (1.5 p λ)
    iq = geom.continuous_torque_nm / (1.5 * p * lam) if lam > 0 else 0.0
    i_rms = iq / sqrt(2.0)  # if Iq is peak; for FOC Iq often peak of fundamental
    # Use Iq as peak q-axis; phase rms ≈ Iq/√2 for sin
    i_phase_rms = abs(iq) / sqrt(2.0)

    # Copper area from J and fill (check consistency with geometry J)
    j = geom.current_density_a_per_mm2
    # ampere-turns per phase roughly N_series * I_rms
    # wire area per path:
    i_path = i_phase_rms / parallel_paths
    wire_mm2 = i_path / j if j > 0 else 0.0

    pitch_od = pi * geom.outer_diameter_m / n_poles
    mag_arc = pitch_od * magnet_cover

    return AfpmElectrical(
        dc_bus_v=float(dc_bus_v),
        turns_per_phase=int(n_series),
        flux_per_pole_wb=float(phi),
        ke_v_per_rad_s=float(ke),
        phase_back_emf_peak_v=float(e_peak),
        line_line_rms_v=float(e_ll_rms),
        iq_rms_a=float(iq),
        phase_current_rms_a=float(i_phase_rms),
        current_density_check_a_per_mm2=float(j),
        slot_pitch_od_mm=float(pitch_od * 1000.0),
        magnet_arc_od_mm=float(mag_arc * 1000.0),
        wire_area_mm2=float(wire_mm2),
        parallel_paths=int(parallel_paths),
        meets_voltage=e_peak <= v_ph_allow * 1.02,
        meets_current_density=True,
    )


def size_afpm_fixed_od(
    continuous_torque_nm: float,
    rpm: float,
    outer_diameter_m: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
    topology: AfpmTopology = AfpmTopology.DUAL_ROTOR,
) -> AfpmGeometry:
    """
    Size at a prescribed OD by backing out required electric loading.

    Used to share tooling OD between upper/lower motors (upper is then
    electromagnetically oversized / lightly loaded).
    """
    if outer_diameter_m <= 0:
        raise ValueError("outer_diameter_m must be positive")
    base = loading_for(tier, cooling)
    from .afpm_geometry import N_GAPS

    k_per_a = torque_coefficient(
        b_avg_t=base.b_avg_t,
        electric_loading_a_per_m=1.0,
        winding_factor=base.winding_factor,
        diameter_ratio=base.diameter_ratio,
        n_gaps=N_GAPS[topology],
    )
    a_req = continuous_torque_nm / (k_per_a * outer_diameter_m**3)
    j_req = base.current_density_a_per_mm2 * (
        a_req / base.electric_loading_a_per_m
    )
    load = replace(
        base,
        electric_loading_a_per_m=float(a_req),
        current_density_a_per_mm2=float(np.clip(j_req, 3.0, 20.0)),
    )
    geom = size_afpm_geometry(
        continuous_torque_nm, rpm, tier=tier, cooling=cooling, loading=load
    )
    # Numerical OD should match target within ~1%
    if abs(geom.outer_diameter_m - outer_diameter_m) / outer_diameter_m > 0.02:
        # Force by tiny A nudge
        a_req *= (geom.outer_diameter_m / outer_diameter_m) ** 3
        load = replace(
            load,
            electric_loading_a_per_m=float(a_req),
            current_density_a_per_mm2=float(
                np.clip(
                    base.current_density_a_per_mm2
                    * (a_req / base.electric_loading_a_per_m),
                    3.0,
                    20.0,
                )
            ),
        )
        geom = size_afpm_geometry(
            continuous_torque_nm, rpm, tier=tier, cooling=cooling, loading=load
        )
    return geom


def size_shared_od_pair(
    torque_upper_nm: float,
    torque_lower_nm: float,
    rpm: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
) -> tuple[AfpmGeometry, AfpmGeometry]:
    """Lower sets OD; upper shares that OD at reduced electric loading."""
    lower = size_afpm_geometry(
        torque_lower_nm, rpm, tier=tier, cooling=cooling
    )
    upper = size_afpm_fixed_od(
        torque_upper_nm,
        rpm,
        lower.outer_diameter_m,
        tier=tier,
        cooling=cooling,
    )
    return upper, lower


def format_electrical_report(elec: AfpmElectrical, *, name: str = "Electrical") -> str:
    ok = lambda f: "OK" if f else "CHECK"
    return "\n".join(
        [
            f"--- {name} ---",
            f"  DC bus:            {elec.dc_bus_v:.0f} V",
            f"  Turns/phase:       {elec.turns_per_phase}  "
            f"(paths {elec.parallel_paths})",
            f"  Φ / pole:          {elec.flux_per_pole_wb*1e3:.3f} mWb",
            f"  ke (ph peak):      {elec.ke_v_per_rad_s:.3f} V·s/rad",
            f"  E_ph peak / LL rms:{elec.phase_back_emf_peak_v:.1f} V / "
            f"{elec.line_line_rms_v:.1f} V  [{ok(elec.meets_voltage)}]",
            f"  Iq peak / I_ph rms:{elec.iq_rms_a:.1f} A / "
            f"{elec.phase_current_rms_a:.1f} A",
            f"  Wire area/path:    {elec.wire_area_mm2:.2f} mm² @ "
            f"{elec.current_density_check_a_per_mm2:.1f} A/mm²",
            f"  Pole pitch OD:     {elec.slot_pitch_od_mm:.1f} mm  "
            f"(magnet arc {elec.magnet_arc_od_mm:.1f} mm)",
        ]
    )


def format_lambda_trade_table(trades: list[DiameterRatioTrade]) -> str:
    best = best_diameter_ratio(trades)
    lines = [
        f"{'λ':>5} {'OD_mm':>7} {'ID_mm':>7} {'R_mm':>5} {'Ax_mm':>6} "
        f"{'Mass':>6} {'Nm/kg':>6} {'poles':>5} {'f_Hz':>5}",
        "-" * 62,
    ]
    for t in trades:
        mark = " *" if t is best or t.diameter_ratio == best.diameter_ratio else ""
        lines.append(
            f"{t.diameter_ratio:5.2f} {t.outer_diameter_m*1000:7.1f} "
            f"{t.inner_diameter_m*1000:7.1f} {t.radial_build_m*1000:5.1f} "
            f"{t.axial_length_m*1000:6.1f} {t.total_mass_kg:6.2f} "
            f"{t.continuous_nm_per_kg:6.1f} {t.n_poles:5d} "
            f"{t.elec_freq_hz:5.0f}{mark}"
        )
    lines.append(
        f"\nBest N·m/kg in λ∈[0.58,0.75]: λ={best.diameter_ratio:.2f}, "
        f"OD={best.outer_diameter_m*1000:.1f} mm, "
        f"ID={best.inner_diameter_m*1000:.1f} mm, "
        f"mass={best.total_mass_kg:.2f} kg, "
        f"{best.continuous_nm_per_kg:.1f} N·m/kg"
    )
    return "\n".join(lines)


def format_twin_geometry_report(
    upper: AfpmGeometry,
    lower: AfpmGeometry,
    *,
    dc_bus_v: float = 200.0,
    shared_od: bool = True,
) -> str:
    eu = estimate_electrical(upper, dc_bus_v=dc_bus_v)
    el = estimate_electrical(lower, dc_bus_v=dc_bus_v)
    from .afpm_geometry import format_afpm_report

    header = "=== Twin AFPM geometry detail ==="
    if shared_od:
        header += "  [shared OD tooling]"
    return "\n".join(
        [
            header,
            format_afpm_report(upper, name="Upper"),
            format_electrical_report(eu, name="Upper electrical"),
            "",
            format_afpm_report(lower, name="Lower"),
            format_electrical_report(el, name="Lower electrical"),
            "",
            f"Combined motor mass: {upper.total_mass_kg + lower.total_mass_kg:.2f} kg",
            f"OD span:             {upper.outer_diameter_m*1000:.1f} → "
            f"{lower.outer_diameter_m*1000:.1f} mm",
        ]
    )
