"""Analytical axial-flux PM geometry sizing (YASA-like dual-rotor).

Torque (per-gap electric loading form):

    T = (π/8) * n_gaps * k_w * B_avg * A_gap * (1 - λ²) * D_out³

where λ = D_in / D_out, A_gap = PER-GAP specific electric loading
[A/m rms ampere-conductors at D_out], B_avg = average air-gap flux density,
k_w = winding factor.

IMPORTANT accounting note (dual-rotor / YASA): the same slot conductors face
both air gaps, so the winding must carry the TOTAL loading

    A_total = n_gaps * A_gap

Copper mass, slot depth, and the winding design are driven by A_total.
This is consistent with the dq torque equation T = (3/2)·p·(N·k_w·Φ)·Iq used
in afpm_detail.estimate_electrical (verified: both give the same N·I).

Yokeless segmented-armature (YASA) dual-rotor is the default topology.
Rotor disks are the magnetic return yoke (NS flux) and must be steel.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from math import pi

import numpy as np


class AfpmTier(str, Enum):
    PRODUCTION = "production"
    ADVANCED = "advanced"
    NEXT_GEN = "next_gen"


class AfpmCooling(str, Enum):
    """Thermal / current-density assumption for geometry sizing."""

    OIL_CONTINUOUS = "oil_continuous"  # needs pump/HX mass (not in motor mass)
    AIR_CONTINUOUS = "air_continuous"  # steady forced/natural air
    AIR_SHORT_DUTY = "air_short_duty"  # sortie-length transient + prop wash


class AfpmTopology(str, Enum):
    """Number of air-gaps participating in torque."""

    SINGLE_SIDED = "single_sided"  # 1 rotor, 1 stator
    DUAL_ROTOR = "dual_rotor"  # TORUS / YASA-like, 2 gaps
    DUAL_STATOR = "dual_stator"  # 1 rotor, 2 stators


N_GAPS = {
    AfpmTopology.SINGLE_SIDED: 1,
    AfpmTopology.DUAL_ROTOR: 2,
    AfpmTopology.DUAL_STATOR: 2,
}

TIER_PEAK_RATIO: dict[AfpmTier, float] = {
    AfpmTier.PRODUCTION: 2.0,
    AfpmTier.ADVANCED: 2.2,
    AfpmTier.NEXT_GEN: 2.5,
}

# Material densities kg/m³
RHO_COPPER = 8960.0
RHO_NDFEB = 7500.0
RHO_STEEL = 7650.0
RHO_SMC = 7400.0
RHO_AL = 2700.0
RHO_COMPOSITE = 1600.0
CP_ACTIVE_J_PER_KG_K = 420.0  # Cu/Fe/NdFeB blend

# Stator circumferential split (matches afpm_layout freeze)
TOOTH_FRACTION = 0.48
SLOT_FRACTION = 1.0 - TOOTH_FRACTION
N_STATOR_SEGMENTS_DEFAULT = 36
# Rotor yoke allowable flux density (4130 / mild steel)
B_YOKE_T = 1.5


@dataclass(frozen=True)
class AfpmLoading:
    """Electromagnetic loadings and cooling-related geometry ratios."""

    b_avg_t: float = 0.75
    electric_loading_a_per_m: float = 35_000.0
    winding_factor: float = 0.95
    diameter_ratio: float = 0.74  # frozen for rotating-frame pitch web track
    current_density_a_per_mm2: float = 10.0
    airgap_m: float = 0.0015
    magnet_remanence_t: float = 1.30
    magnet_cover: float = 0.75
    fill_factor: float = 0.45
    max_elec_freq_hz: float = 400.0
    tip_speed_limit_mps: float = 80.0
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY
    housing_mass_fraction: float = 0.22  # fins / potting / endbells
    # Motor electromagnetic efficiency (shaft / motor input); ESC separate
    motor_efficiency: float = 0.93
    # Forced-air convection (prop wash over finned housing)
    convection_w_per_m2k: float = 90.0
    max_winding_rise_k: float = 110.0  # short-duty Class H-ish


def loading_for(
    tier: AfpmTier,
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
) -> AfpmLoading:
    """
    Resolve EM loadings for technology tier × cooling mode.

    Oil-continuous uses the aggressive J/A that previously floated the mass
    budget without counting the oil loop. Air-short-duty is the default for
    DARPA Lift: no pump/HX, transient thermal over a ~15–20 min sortie.
    """
    if cooling == AfpmCooling.OIL_CONTINUOUS:
        table = {
            AfpmTier.PRODUCTION: AfpmLoading(
                b_avg_t=0.72,
                electric_loading_a_per_m=32_000.0,
                current_density_a_per_mm2=11.0,
                airgap_m=0.0015,
                cooling=cooling,
                housing_mass_fraction=0.16,
                convection_w_per_m2k=800.0,  # liquid jacket effective
                max_winding_rise_k=70.0,
                motor_efficiency=0.94,
            ),
            AfpmTier.ADVANCED: AfpmLoading(
                b_avg_t=0.80,
                electric_loading_a_per_m=40_000.0,
                current_density_a_per_mm2=14.0,
                airgap_m=0.0012,
                cooling=cooling,
                housing_mass_fraction=0.18,
                convection_w_per_m2k=1000.0,
                max_winding_rise_k=70.0,
                motor_efficiency=0.94,
            ),
            AfpmTier.NEXT_GEN: AfpmLoading(
                b_avg_t=0.85,
                electric_loading_a_per_m=48_000.0,
                current_density_a_per_mm2=18.0,
                airgap_m=0.0010,
                diameter_ratio=0.62,
                cooling=cooling,
                housing_mass_fraction=0.16,
                convection_w_per_m2k=1200.0,
                max_winding_rise_k=70.0,
                motor_efficiency=0.95,
            ),
        }
    elif cooling == AfpmCooling.AIR_CONTINUOUS:
        table = {
            AfpmTier.PRODUCTION: AfpmLoading(
                b_avg_t=0.70,
                electric_loading_a_per_m=26_000.0,
                current_density_a_per_mm2=7.5,
                airgap_m=0.002,
                cooling=cooling,
                housing_mass_fraction=0.28,
                convection_w_per_m2k=70.0,
                max_winding_rise_k=85.0,
                motor_efficiency=0.92,
            ),
            AfpmTier.ADVANCED: AfpmLoading(
                b_avg_t=0.75,
                electric_loading_a_per_m=30_000.0,
                current_density_a_per_mm2=8.5,
                airgap_m=0.0015,
                cooling=cooling,
                housing_mass_fraction=0.28,
                convection_w_per_m2k=80.0,
                max_winding_rise_k=85.0,
                motor_efficiency=0.93,
            ),
            AfpmTier.NEXT_GEN: AfpmLoading(
                b_avg_t=0.78,
                electric_loading_a_per_m=33_000.0,
                current_density_a_per_mm2=9.5,
                airgap_m=0.0013,
                diameter_ratio=0.63,
                cooling=cooling,
                housing_mass_fraction=0.26,
                convection_w_per_m2k=90.0,
                max_winding_rise_k=85.0,
                motor_efficiency=0.93,
            ),
        }
    else:  # AIR_SHORT_DUTY — default for Lift Challenge
        table = {
            AfpmTier.PRODUCTION: AfpmLoading(
                b_avg_t=0.72,
                electric_loading_a_per_m=30_000.0,
                current_density_a_per_mm2=9.0,
                airgap_m=0.0018,
                cooling=cooling,
                housing_mass_fraction=0.26,
                convection_w_per_m2k=85.0,
                max_winding_rise_k=110.0,
                motor_efficiency=0.92,
            ),
            AfpmTier.ADVANCED: AfpmLoading(
                b_avg_t=0.78,
                electric_loading_a_per_m=34_000.0,
                current_density_a_per_mm2=10.5,
                airgap_m=0.0014,
                cooling=cooling,
                housing_mass_fraction=0.26,
                convection_w_per_m2k=100.0,  # strong prop/rotor wash
                max_winding_rise_k=110.0,
                motor_efficiency=0.93,
            ),
            AfpmTier.NEXT_GEN: AfpmLoading(
                b_avg_t=0.82,
                electric_loading_a_per_m=38_000.0,
                current_density_a_per_mm2=12.0,
                airgap_m=0.0012,
                diameter_ratio=0.62,
                cooling=cooling,
                housing_mass_fraction=0.24,
                convection_w_per_m2k=110.0,
                max_winding_rise_k=120.0,
                motor_efficiency=0.94,
            ),
        }
    return table[tier]


# Shared two-motor oil loop (pump, HX, oil, hoses, jackets) — not in motor mass
OIL_LOOP_MASS_KG = 1.86

# Back-compat: oil-continuous loadings by tier
TIER_LOADING: dict[AfpmTier, AfpmLoading] = {
    t: loading_for(t, AfpmCooling.OIL_CONTINUOUS) for t in AfpmTier
}

@dataclass(frozen=True)
class AfpmGeometry:
    topology: AfpmTopology
    tier: AfpmTier
    cooling: AfpmCooling
    continuous_torque_nm: float
    peak_torque_nm: float
    rpm: float
    outer_diameter_m: float
    inner_diameter_m: float
    diameter_ratio: float
    axial_length_m: float
    airgap_m: float
    magnet_thickness_m: float
    rotor_disk_thickness_m: float
    stator_axial_m: float
    n_poles: int
    n_pole_pairs: int
    elec_freq_hz: float
    b_avg_t: float
    electric_loading_a_per_m: float
    current_density_a_per_mm2: float
    copper_mass_kg: float
    magnet_mass_kg: float
    steel_mass_kg: float
    structure_mass_kg: float
    active_mass_kg: float
    total_mass_kg: float
    continuous_nm_per_kg: float
    continuous_power_w: float
    shear_stress_kpa: float
    rotor_tip_speed_mps: float
    meets_tip_speed: bool
    meets_freq: bool
    motor_efficiency: float
    housing_mass_fraction: float
    convection_w_per_m2k: float
    max_winding_rise_k: float
    cooled_surface_m2: float

    @property
    def outer_radius_m(self) -> float:
        return 0.5 * self.outer_diameter_m

    @property
    def aspect_ratio(self) -> float:
        return self.axial_length_m / self.outer_diameter_m


@dataclass(frozen=True)
class AfpmThermalResult:
    """Lumped transient thermal check over a mission energy dump."""

    loss_energy_j: float
    winding_rise_k: float
    max_winding_rise_k: float
    rejected_energy_j: float
    stored_energy_j: float
    meets_thermal: bool
    cooling: AfpmCooling


def cooled_surface_area(outer_diameter_m: float, axial_length_m: float) -> float:
    """Finned housing approx: periphery + both faces with 2.5× fin factor."""
    peri = pi * outer_diameter_m * axial_length_m
    faces = 2.0 * 0.25 * pi * outer_diameter_m**2
    return float(2.5 * (peri + 0.5 * faces))


def motor_loss_power(shaft_power_w: float, motor_efficiency: float) -> float:
    if not 0 < motor_efficiency <= 1:
        raise ValueError("motor_efficiency must be in (0, 1]")
    return float(shaft_power_w * (1.0 / motor_efficiency - 1.0))


def evaluate_mission_thermal(
    geom: AfpmGeometry,
    *,
    shaft_energy_j: float,
    mission_time_s: float,
    amb_rise_bias_k: float = 0.0,
) -> AfpmThermalResult:
    """
    Lumped thermal: losses heat the active mass while forced air rejects heat.

    Assumes linear temperature rise so average ΔT for rejection is ½ final rise:
        m cp ΔT = E_loss - ½ h A ΔT t
        ΔT = E_loss / (m cp + ½ h A t)
    """
    e_loss = shaft_energy_j * (1.0 / geom.motor_efficiency - 1.0)
    m_th = max(geom.active_mass_kg, 0.05)
    denom = m_th * CP_ACTIVE_J_PER_KG_K + 0.5 * geom.convection_w_per_m2k * (
        geom.cooled_surface_m2 * mission_time_s
    )
    rise = e_loss / denom if denom > 0 else 1e9
    rise += amb_rise_bias_k
    rejected = 0.5 * geom.convection_w_per_m2k * geom.cooled_surface_m2 * rise * mission_time_s
    stored = e_loss - rejected
    return AfpmThermalResult(
        loss_energy_j=float(e_loss),
        winding_rise_k=float(rise),
        max_winding_rise_k=float(geom.max_winding_rise_k),
        rejected_energy_j=float(max(rejected, 0.0)),
        stored_energy_j=float(stored),
        meets_thermal=rise <= geom.max_winding_rise_k + 1e-9,
        cooling=geom.cooling,
    )


def torque_coefficient(
    *,
    b_avg_t: float,
    electric_loading_a_per_m: float,
    winding_factor: float,
    diameter_ratio: float,
    n_gaps: int,
) -> float:
    """T = K * D_out³  with K from the dual/single gap sizing equation."""
    return (
        (pi / 8.0)
        * n_gaps
        * winding_factor
        * b_avg_t
        * electric_loading_a_per_m
        * (1.0 - diameter_ratio**2)
    )


def outer_diameter_for_torque(
    torque_nm: float,
    loading: AfpmLoading,
    topology: AfpmTopology = AfpmTopology.DUAL_ROTOR,
) -> float:
    n_gaps = N_GAPS[topology]
    k = torque_coefficient(
        b_avg_t=loading.b_avg_t,
        electric_loading_a_per_m=loading.electric_loading_a_per_m,
        winding_factor=loading.winding_factor,
        diameter_ratio=loading.diameter_ratio,
        n_gaps=n_gaps,
    )
    if k <= 0:
        raise ValueError("invalid loading / topology for torque coefficient")
    return float((torque_nm / k) ** (1.0 / 3.0))


def choose_pole_count(
    rpm: float,
    outer_diameter_m: float,
    *,
    max_elec_freq_hz: float = 400.0,
    min_poles: int = 8,
    max_poles: int = 40,
) -> int:
    """Even pole count maximizing poles under frequency and tooth-pitch limits."""
    if rpm <= 0:
        raise ValueError("rpm must be positive")
    # f = p/2 * rpm/60  =>  p = 2 * f * 60 / rpm
    p_max_freq = int(2.0 * max_elec_freq_hz * 60.0 / rpm)
    p_max_freq = p_max_freq - (p_max_freq % 2)
    # Keep magnet pitch at OD above ~12 mm for manufacturability
    pitch_min = 0.012
    p_max_pitch = int(pi * outer_diameter_m / pitch_min)
    p_max_pitch = p_max_pitch - (p_max_pitch % 2)
    p = min(max_poles, p_max_freq, p_max_pitch)
    p = max(min_poles, p)
    if p % 2:
        p -= 1
    return int(p)


def _magnet_thickness(loading: AfpmLoading) -> float:
    """Crude hm from Bg ≈ Br * hm / (hm + 2g) for dual-gap reluctance path."""
    br = loading.magnet_remanence_t
    bg = loading.b_avg_t / 0.9  # peak ~ avg/0.9 for flat-top
    g = loading.airgap_m
    # bg/br = hm/(hm+2g) => hm = 2g * (bg/br) / (1 - bg/br)
    ratio = min(bg / br, 0.85)
    hm = 2.0 * g * ratio / (1.0 - ratio)
    return float(np.clip(hm, 0.002, 0.012))


def _stator_axial_length(loading: AfpmLoading, n_gaps: int) -> float:
    """
    Winding window axial depth from TOTAL electric loading.

    Conductors run radially and pack into slots occupying SLOT_FRACTION of
    the circumference at bare-copper fill `fill_factor`:

        A_total = n_gaps * A_gap = J * fill * slot_fraction * h_axial

    +5% for bobbin walls / shoe features.
    """
    j = loading.current_density_a_per_mm2 * 1e6
    a_total = n_gaps * loading.electric_loading_a_per_m
    h_cu = a_total / (j * loading.fill_factor * SLOT_FRACTION)
    return float(np.clip(h_cu * 1.05, 0.008, 0.060))


def _rotor_yoke_thickness(
    flux_per_pole_wb: float,
    radial_build_m: float,
) -> float:
    """Rotor disk carries half the pole flux circumferentially (NS return)."""
    if radial_build_m <= 0:
        return 0.003
    t = 0.5 * flux_per_pole_wb / (B_YOKE_T * radial_build_m)
    return float(np.clip(t, 0.0015, 0.008))


def size_afpm_geometry(
    continuous_torque_nm: float,
    rpm: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
    topology: AfpmTopology = AfpmTopology.DUAL_ROTOR,
    loading: AfpmLoading | None = None,
) -> AfpmGeometry:
    """
    Size a direct-drive AFPM for the given continuous torque and RPM.

    Default cooling is air short-duty (no oil loop mass). Mass includes
    finned/potted housing fraction from the loading preset.
    """
    if continuous_torque_nm <= 0 or rpm <= 0:
        raise ValueError("torque and rpm must be positive")

    load = loading or loading_for(tier, cooling)
    n_gaps = N_GAPS[topology]
    d_out = outer_diameter_for_torque(continuous_torque_nm, load, topology)
    d_in = load.diameter_ratio * d_out
    d_mean = 0.5 * (d_out + d_in)
    radial_build = 0.5 * (d_out - d_in)
    area_ring = 0.25 * pi * (d_out**2 - d_in**2)
    n_poles = choose_pole_count(
        rpm, d_out, max_elec_freq_hz=load.max_elec_freq_hz
    )
    n_pairs = n_poles // 2
    f_elec = n_pairs * rpm / 60.0
    flux_pole = load.b_avg_t * area_ring / n_poles

    hm = _magnet_thickness(load)
    h_stator = _stator_axial_length(load, n_gaps)
    t_yoke = _rotor_yoke_thickness(flux_pole, radial_build)
    h_rotor_disk = hm + t_yoke
    n_rotors = 2 if topology == AfpmTopology.DUAL_ROTOR else 1
    n_stators = 2 if topology == AfpmTopology.DUAL_STATOR else 1
    axial = (
        n_rotors * h_rotor_disk
        + n_stators * h_stator
        + n_gaps * load.airgap_m
    )

    n_magnet_faces = n_gaps
    vol_mag = n_magnet_faces * area_ring * hm * load.magnet_cover
    m_mag = vol_mag * RHO_NDFEB

    # Copper from the dq torque requirement (same N·I the winding must carry):
    #   T = 1.5·√2 · p · k_w · Φ · (N·I_rms)   per phase, 3 phases total.
    # Mean turn wraps the tooth perimeter (2×radial + 2×tooth width) + ends.
    ni_phase = continuous_torque_nm / (
        1.5 * np.sqrt(2.0) * n_pairs * load.winding_factor * flux_pole
    )
    tooth_w = TOOTH_FRACTION * pi * d_mean / N_STATOR_SEGMENTS_DEFAULT
    mtl = 2.0 * radial_build + 2.0 * tooth_w + 0.020  # bends/leads/build-out
    j = load.current_density_a_per_mm2 * 1e6
    m_cu = 3.0 * (ni_phase / j) * mtl * RHO_COPPER

    if topology == AfpmTopology.DUAL_ROTOR:
        # SMC teeth (yokeless armature) + steel rotor yokes (NS return path)
        m_smc = TOOTH_FRACTION * area_ring * h_stator * RHO_SMC * 1.10
        m_yokes = n_rotors * area_ring * t_yoke * RHO_STEEL
        m_steel = m_smc + m_yokes
    else:
        vol_steel = n_rotors * area_ring * max(0.004, 2.0 * hm)
        m_steel = vol_steel * RHO_STEEL

    # Hub / spider / misc structure (rotor carriers are counted in m_steel)
    m_struct = (
        n_rotors * area_ring * 0.0015 * RHO_AL
        + 0.15 * pi * d_out * axial * 0.003 * RHO_AL
    )

    active = m_mag + m_cu + m_steel + m_struct
    total = active * (1.0 + load.housing_mass_fraction)
    surf = cooled_surface_area(d_out, axial)

    omega = rpm * 2.0 * pi / 60.0
    power = continuous_torque_nm * omega
    denom = (2.0 * pi / 3.0) * ((0.5 * d_out) ** 3 - (0.5 * d_in) ** 3) * n_gaps
    shear = continuous_torque_nm / denom if denom > 0 else 0.0
    tip = omega * 0.5 * d_out
    peak = continuous_torque_nm * TIER_PEAK_RATIO[tier]

    return AfpmGeometry(
        topology=topology,
        tier=tier,
        cooling=load.cooling,
        continuous_torque_nm=float(continuous_torque_nm),
        peak_torque_nm=float(peak),
        rpm=float(rpm),
        outer_diameter_m=float(d_out),
        inner_diameter_m=float(d_in),
        diameter_ratio=float(load.diameter_ratio),
        axial_length_m=float(axial),
        airgap_m=float(load.airgap_m),
        magnet_thickness_m=float(hm),
        rotor_disk_thickness_m=float(h_rotor_disk),
        stator_axial_m=float(h_stator),
        n_poles=int(n_poles),
        n_pole_pairs=int(n_pairs),
        elec_freq_hz=float(f_elec),
        b_avg_t=float(load.b_avg_t),
        electric_loading_a_per_m=float(load.electric_loading_a_per_m),
        current_density_a_per_mm2=float(load.current_density_a_per_mm2),
        copper_mass_kg=float(m_cu),
        magnet_mass_kg=float(m_mag),
        steel_mass_kg=float(m_steel),
        structure_mass_kg=float(m_struct),
        active_mass_kg=float(active),
        total_mass_kg=float(total),
        continuous_nm_per_kg=float(continuous_torque_nm / total),
        continuous_power_w=float(power),
        shear_stress_kpa=float(shear / 1000.0),
        rotor_tip_speed_mps=float(tip),
        meets_tip_speed=tip <= load.tip_speed_limit_mps + 1e-9,
        meets_freq=f_elec <= load.max_elec_freq_hz + 1e-9,
        motor_efficiency=float(load.motor_efficiency),
        housing_mass_fraction=float(load.housing_mass_fraction),
        convection_w_per_m2k=float(load.convection_w_per_m2k),
        max_winding_rise_k=float(load.max_winding_rise_k),
        cooled_surface_m2=float(surf),
    )


def size_twin_afpm_geometry(
    torque_upper_nm: float,
    torque_lower_nm: float,
    rpm: float,
    *,
    tier: AfpmTier = AfpmTier.ADVANCED,
    cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
    topology: AfpmTopology = AfpmTopology.DUAL_ROTOR,
) -> tuple[AfpmGeometry, AfpmGeometry]:
    """Size independent upper/lower direct-drive AFPMs at shared RPM."""
    upper = size_afpm_geometry(
        torque_upper_nm, rpm, tier=tier, cooling=cooling, topology=topology
    )
    lower = size_afpm_geometry(
        torque_lower_nm, rpm, tier=tier, cooling=cooling, topology=topology
    )
    return upper, lower


def format_afpm_report(
    geom: AfpmGeometry,
    *,
    name: str = "AFPM",
    thermal: AfpmThermalResult | None = None,
) -> str:
    ok = lambda f: "OK" if f else "CHECK"
    lines = [
        f"=== {name} ({geom.topology.value}, {geom.tier.value}, "
        f"{geom.cooling.value}) ===",
        f"Torque cont/peak:   {geom.continuous_torque_nm:.1f} / "
        f"{geom.peak_torque_nm:.1f} N·m",
        f"RPM / power:        {geom.rpm:.0f} rpm / "
        f"{geom.continuous_power_w/1000:.2f} kW",
        f"OD / ID / λ:        {geom.outer_diameter_m*1000:.1f} / "
        f"{geom.inner_diameter_m*1000:.1f} mm / {geom.diameter_ratio:.2f}",
        f"Axial length:       {geom.axial_length_m*1000:.1f} mm  "
        f"(stator {geom.stator_axial_m*1000:.1f}, "
        f"magnet {geom.magnet_thickness_m*1000:.1f}, "
        f"gap {geom.airgap_m*1000:.1f})",
        f"Poles / f_elec:     {geom.n_poles} / {geom.elec_freq_hz:.0f} Hz  "
        f"[{ok(geom.meets_freq)}]",
        f"Bg / A / J:         {geom.b_avg_t:.2f} T / "
        f"{geom.electric_loading_a_per_m/1000:.0f} kA/m / "
        f"{geom.current_density_a_per_mm2:.1f} A/mm²",
        f"Airgap shear:       {geom.shear_stress_kpa:.1f} kPa",
        f"Rotor tip speed:    {geom.rotor_tip_speed_mps:.1f} m/s  "
        f"[{ok(geom.meets_tip_speed)}]",
        f"Mass total:         {geom.total_mass_kg:.2f} kg  "
        f"({geom.continuous_nm_per_kg:.1f} N·m/kg)  "
        f"[housing ×{1+geom.housing_mass_fraction:.2f}]",
        f"  copper/magnet:    {geom.copper_mass_kg:.2f} / "
        f"{geom.magnet_mass_kg:.2f} kg",
        f"  steel/structure:  {geom.steel_mass_kg:.2f} / "
        f"{geom.structure_mass_kg:.2f} kg",
        f"Motor η / hA:       {geom.motor_efficiency:.0%} / "
        f"{geom.convection_w_per_m2k:.0f} W/m²K · "
        f"{geom.cooled_surface_m2*1e4:.0f} cm²",
    ]
    if thermal is not None:
        lines.append(
            f"Mission ΔT wind:    {thermal.winding_rise_k:.0f} K  "
            f"(limit {thermal.max_winding_rise_k:.0f} K)  "
            f"[{ok(thermal.meets_thermal)}]"
        )
    return "\n".join(lines)
