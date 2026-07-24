"""Physical layout for the frozen shared-OD dual-rotor AFPM.

Design freezes (2:1 DARPA Lift baseline):
  - Topology: yokeless segmented armature (YASA-like), dual rotor, NS flux
  - Shared OD tooling for upper & lower; lower sets electromagnetic loading
  - Air short-duty cooling, 200 V DC bus
  - Stator: 36 SMC/soft-iron segments, concentrated coils, 3-phase
  - Rotor: 30 sector NdFeB magnets per disk × 2 disks on steel yoke carriers
    (NS flux returns circumferentially through the rotor disks — they must
    be magnetic steel, not Al)
  - Through-bore for coaxial mast; thin-section bearing pair
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from math import pi
from typing import Any

from .afpm import DEFAULT_DC_BUS_V
from .afpm_detail import AfpmElectrical, estimate_electrical
from .afpm_geometry import AfpmGeometry


# --- Architecture freezes ---
N_STATOR_SEGMENTS = 36
N_PHASES = 3
MAGNET_GRADE = "N42SH"  # short-duty thermal headroom vs N42
ROTOR_CARRIER = "steel_4130_yoke"  # magnetic return path (NS flux)
HUB_MATERIAL = "Al7075-T6"  # non-flux-carrying rotating parts
STATOR_CORE = "SMC_Somaloy"  # soft magnetic composite segments
MAGNET_RETENTION = "adhesive_epoxy_plus_circumferential_wrap"
BEARING_TYPE = "deep_groove_ball_pair_wave_spring_preload"
HOUSING = "finned_Al6061_band"

# Standard catalog slim deep-groove bearings (bore, OD, width, designation).
# Ordered largest-bore first; pick the largest that fits the radial stack.
# All are stock items (SKF/NSK/NTN 618xx series) — no specialty bearings.
BEARING_CATALOG = (
    (100.0, 125.0, 13.0, "61820-2RZ"),
    (90.0, 115.0, 13.0, "61818-2RZ"),
    (85.0, 110.0, 13.0, "61817-2RZ"),
    (80.0, 100.0, 10.0, "61816-2RZ"),
    (75.0, 95.0, 10.0, "61815-2RS"),
    (70.0, 90.0, 10.0, "61814-2RS"),
    (65.0, 85.0, 10.0, "61813-2RS"),
    (60.0, 78.0, 10.0, "61812-2RS"),
    (55.0, 72.0, 9.0, "61811-2RS"),
    (50.0, 65.0, 7.0, "61810-2RS"),
)


def _pick_bearing(
    carrier_id_mm: float, mast_od_mm: float
) -> tuple[float, float, float, str]:
    """Largest catalog bearing whose OD clears the carrier bore and whose
    bore leaves hub wall + mast clearance."""
    for bore, od, width, name in BEARING_CATALOG:
        hub_od = bore - 0.25
        hub_bore = hub_od - 7.0
        if od <= carrier_id_mm - 1.5 and hub_bore >= mast_od_mm + 4.0:
            return bore, od, width, name
    raise ValueError("no standard catalog bearing fits the radial stack")


@dataclass(frozen=True)
class RadialDimensionsMm:
    """Manufacturing-rounded radial envelope (mm)."""

    od_active: float
    id_active: float
    od_housing: float
    id_bore: float  # mast / through clear
    magnet_od: float
    magnet_id: float
    mean_diameter: float
    radial_build: float


@dataclass(frozen=True)
class AxialStackMm:
    """Axial stack from one endbell face to the other (mm)."""

    endbell_a: float
    bearing_stack: float
    rotor_disk_a: float  # carrier + magnet
    airgap_a: float
    stator_core: float
    winding_overhang_extra: float  # beyond core if any
    airgap_b: float
    rotor_disk_b: float
    endbell_b: float
    total_package: float
    active_stack: float  # magnets+gaps+stator only


@dataclass(frozen=True)
class StatorLayout:
    n_segments: int
    n_phases: int
    segments_per_phase: int
    coils_per_phase: int
    turns_per_coil: int
    turns_series_per_phase: int
    parallel_paths: int
    coil_span_segments: int
    segment_pitch_deg: float
    core_material: str
    tooth_width_mean_mm: float
    slot_opening_mean_mm: float
    coil_window_radial_mm: float
    coil_window_axial_mm: float


@dataclass(frozen=True)
class RotorLayout:
    n_poles: int
    magnets_per_disk: int
    n_disks: int
    magnet_grade: str
    magnet_thickness_mm: float
    magnet_arc_deg: float
    magnet_arc_od_mm: float
    carrier_material: str
    carrier_thickness_mm: float
    retention: str
    pole_pitch_od_mm: float


@dataclass(frozen=True)
class MechanicalInterface:
    bearing_type: str
    bearing_bore_mm: float
    bearing_od_mm: float
    through_bore_mm: float
    mast_clearance_mm: float
    housing: str
    fin_height_mm: float
    fin_count_hint: int
    mounting: str
    mass_budget_kg: float


@dataclass(frozen=True)
class AfpmPhysicalLayout:
    """Full physical layout for one AFPM (upper or lower)."""

    role: str  # "upper" | "lower"
    geometry: AfpmGeometry
    electrical: AfpmElectrical
    radial: RadialDimensionsMm
    axial: AxialStackMm
    stator: StatorLayout
    rotor: RotorLayout
    mechanical: MechanicalInterface
    notes: tuple[str, ...]

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        # geometry is nested dataclass with enums — stringify via report helpers
        d.pop("geometry", None)
        d["geometry_od_mm"] = self.geometry.outer_diameter_m * 1000.0
        d["geometry_id_mm"] = self.geometry.inner_diameter_m * 1000.0
        d["torque_nm"] = self.geometry.continuous_torque_nm
        d["rpm"] = self.geometry.rpm
        return d


def _round_mm(x_m: float, step: float = 0.1) -> float:
    return round(x_m * 1000.0 / step) * step


def build_physical_layout(
    geom: AfpmGeometry,
    *,
    role: str,
    dc_bus_v: float = DEFAULT_DC_BUS_V,
    parallel_paths: int = 2,
    mast_od_mm: float = 40.0,
) -> AfpmPhysicalLayout:
    """
    Map analytic geometry → rounded physical layout.

    Electrical terminals from series-equivalent winding (parallel_paths only
    splits coils/wire). parallel_paths=2 → fewer coils in series per path,
    thicker turns/coil, half current per conductor path.
    """
    # Terminal electricals: do not fold parallel_paths into ke (that double-counts I)
    elec = estimate_electrical(geom, dc_bus_v=dc_bus_v, parallel_paths=1)
    n_series = elec.turns_per_phase
    coils_per_phase = N_STATOR_SEGMENTS // N_PHASES  # 12
    if parallel_paths < 1 or coils_per_phase % parallel_paths != 0:
        parallel_paths = 1
    coils_per_path = coils_per_phase // parallel_paths
    turns_per_coil = max(1, int(round(n_series / coils_per_path)))
    # Update series count to what the coil build actually realizes
    n_series_realized = turns_per_coil * coils_per_path
    i_path = elec.phase_current_rms_a / parallel_paths
    wire_mm2 = i_path / geom.current_density_a_per_mm2

    od = geom.outer_diameter_m
    id_ = geom.inner_diameter_m
    mean_d = 0.5 * (od + id_)
    radial_build = 0.5 * (od - id_)

    # Housing + fins outside active OD; bore inside active ID for mast
    fin_h = 6.0
    od_hous = _round_mm(od) + 2.0 * fin_h

    # Radial stack under the active ID (single source of truth; the CAD
    # exporter enforces the same ordering):
    #   hub bore < hub OD < bearing bore < bearing OD < carrier ID < active ID
    # Bearings snap to standard catalog sizes — no specialty parts.
    carrier_id = _round_mm(id_) - 4.0
    brg_bore, brg_od, brg_w, brg_name = _pick_bearing(carrier_id, mast_od_mm)
    hub_od = round(brg_bore - 0.25, 2)
    hub_bore = round(hub_od - 7.0, 2)  # ~3.5 mm hub wall
    id_bore = max(hub_bore, mast_od_mm + 4.0)

    radial = RadialDimensionsMm(
        od_active=_round_mm(od),
        id_active=_round_mm(id_),
        od_housing=od_hous,
        id_bore=id_bore,
        magnet_od=_round_mm(od) - 0.4,
        magnet_id=_round_mm(id_) + 0.4,
        mean_diameter=_round_mm(mean_d),
        radial_build=_round_mm(radial_build),
    )

    # Axial: endbells + bearings + 2 rotors + 2 gaps + stator
    endbell = 4.0
    bearing_ax = 2.0 * brg_w + 2.0  # one bearing each end + wave springs
    rotor_disk = _round_mm(geom.rotor_disk_thickness_m)
    gap = _round_mm(geom.airgap_m, 0.05)
    stator = _round_mm(geom.stator_axial_m, 0.05)
    overhang = 1.0  # potting / coil slight overhang
    active = 2.0 * rotor_disk + 2.0 * gap + stator
    total = 2.0 * endbell + bearing_ax + active + overhang

    axial = AxialStackMm(
        endbell_a=endbell,
        bearing_stack=bearing_ax,
        rotor_disk_a=rotor_disk,
        airgap_a=gap,
        stator_core=stator,
        winding_overhang_extra=overhang,
        airgap_b=gap,
        rotor_disk_b=rotor_disk,
        endbell_b=endbell,
        total_package=round(total, 1),
        active_stack=round(active, 1),
    )

    seg_pitch = 360.0 / N_STATOR_SEGMENTS
    # Mean circumference tooth/slot ~48/52 — opens coil windows for AWG pack
    circ_mean = pi * mean_d * 1000.0
    pitch_mean = circ_mean / N_STATOR_SEGMENTS
    tooth_w = 0.48 * pitch_mean
    slot_w = 0.52 * pitch_mean

    stator_layout = StatorLayout(
        n_segments=N_STATOR_SEGMENTS,
        n_phases=N_PHASES,
        segments_per_phase=coils_per_phase,
        coils_per_phase=coils_per_phase,
        turns_per_coil=turns_per_coil,
        turns_series_per_phase=n_series_realized,
        parallel_paths=parallel_paths,
        coil_span_segments=1,
        segment_pitch_deg=seg_pitch,
        core_material=STATOR_CORE,
        tooth_width_mean_mm=round(tooth_w, 2),
        slot_opening_mean_mm=round(slot_w, 2),
        coil_window_radial_mm=round(radial_build * 1000.0 * 0.85, 1),
        coil_window_axial_mm=stator,
    )

    pole_pitch = pi * od * 1000.0 / geom.n_poles
    mag_arc_deg = 360.0 / geom.n_poles * 0.75
    rotor_layout = RotorLayout(
        n_poles=geom.n_poles,
        magnets_per_disk=geom.n_poles,
        n_disks=2,
        magnet_grade=MAGNET_GRADE,
        magnet_thickness_mm=_round_mm(geom.magnet_thickness_m, 0.05),
        magnet_arc_deg=round(mag_arc_deg, 2),
        magnet_arc_od_mm=round(pole_pitch * 0.75, 2),
        carrier_material=ROTOR_CARRIER,
        carrier_thickness_mm=round(rotor_disk - _round_mm(geom.magnet_thickness_m, 0.05), 2),
        retention=MAGNET_RETENTION,
        pole_pitch_od_mm=round(pole_pitch, 2),
    )

    mech = MechanicalInterface(
        bearing_type=f"{BEARING_TYPE} (2× {brg_name})",
        bearing_bore_mm=brg_bore,
        bearing_od_mm=brg_od,
        through_bore_mm=id_bore,
        mast_clearance_mm=round(id_bore - mast_od_mm, 1),
        housing=HOUSING,
        fin_height_mm=fin_h,
        fin_count_hint=36,
        mounting="front_flange_to_mast_carrier_6x_M4",
        mass_budget_kg=round(geom.total_mass_kg, 2),
    )

    notes = (
        f"{role}: shared-OD family; electromagnetic loading "
        f"A={geom.electric_loading_a_per_m/1000:.1f} kA/m, "
        f"J={geom.current_density_a_per_mm2:.1f} A/mm²",
        "NS dual-rotor: magnets face stator; flux crosses one segment axially",
        "Upper & lower share laminations/carriers; winding current differs",
        f"Target package mass ≤ {geom.total_mass_kg:.2f} kg including housing",
        "First article: adhesive magnet bond + composite hoop wrap; "
        "qualify retention to 1.5× peak rpm",
    )
    return AfpmPhysicalLayout(
        role=role,
        geometry=geom,
        electrical=elec,
        radial=radial,
        axial=axial,
        stator=stator_layout,
        rotor=rotor_layout,
        mechanical=mech,
        notes=notes,
    )


def build_twin_layouts(
    upper: AfpmGeometry,
    lower: AfpmGeometry,
    *,
    dc_bus_v: float = DEFAULT_DC_BUS_V,
    mast_od_mm: float = 40.0,
) -> tuple[AfpmPhysicalLayout, AfpmPhysicalLayout]:
    return (
        build_physical_layout(
            upper, role="upper", dc_bus_v=dc_bus_v, mast_od_mm=mast_od_mm
        ),
        build_physical_layout(
            lower, role="lower", dc_bus_v=dc_bus_v, mast_od_mm=mast_od_mm
        ),
    )


def ascii_cross_section(layout: AfpmPhysicalLayout) -> str:
    """Simple axial cross-section sketch (not to scale)."""
    a = layout.axial
    r = layout.radial
    return "\n".join(
        [
            f"Axial cross-section — {layout.role}  "
            f"(OD {r.od_active:.1f} / ID {r.id_active:.1f} mm, "
            f"package {a.total_package:.1f} mm)",
            "",
            "  | endbell | brg | rotor+mag | gap | STATOR | gap | rotor+mag | endbell |",
            f"  |  {a.endbell_a:4.1f}   |{a.bearing_stack:4.1f}|   {a.rotor_disk_a:4.1f}    |"
            f"{a.airgap_a:4.2f}| {a.stator_core:5.1f}  |{a.airgap_b:4.2f}|   {a.rotor_disk_b:4.1f}    |"
            f"  {a.endbell_b:4.1f}   |  mm",
            "",
            "           <——— through-bore for coaxial mast ———>",
            f"           bore Ø{r.id_bore:.1f} mm  (mast clearance "
            f"{layout.mechanical.mast_clearance_mm:.1f} mm)",
            f"           housing Ø{r.od_housing:.1f} mm with "
            f"{layout.mechanical.fin_height_mm:.0f} mm fins",
        ]
    )


def format_layout_report(
    upper: AfpmPhysicalLayout,
    lower: AfpmPhysicalLayout,
) -> str:
    lines = [
        "=== AFPM physical layout (shared OD, 200 V) ===",
        "",
        "Architecture freezes:",
        f"  stator:   {N_STATOR_SEGMENTS}× {STATOR_CORE} segments, "
        f"concentrated coils, {N_PHASES}-phase",
        f"  rotor:    {lower.rotor.n_poles} poles × 2 disks, {MAGNET_GRADE}, "
        f"{ROTOR_CARRIER} carrier",
        f"  retention:{MAGNET_RETENTION}",
        f"  bearings: {BEARING_TYPE}",
        f"  housing:  {HOUSING}",
        "",
        ascii_cross_section(lower),
        "",
        "--- CAD dimension table (mm) — shared unless noted ---",
        f"{'Item':<32} {'Upper':>10} {'Lower':>10}",
        "-" * 54,
    ]

    def row(label: str, u: float, l: float, nd: int = 1) -> None:
        lines.append(f"{label:<32} {u:>10.{nd}f} {l:>10.{nd}f}")

    row("Active OD", upper.radial.od_active, lower.radial.od_active)
    row("Active ID", upper.radial.id_active, lower.radial.id_active)
    row("Housing OD", upper.radial.od_housing, lower.radial.od_housing)
    row("Through bore", upper.radial.id_bore, lower.radial.id_bore)
    row("Package axial", upper.axial.total_package, lower.axial.total_package)
    row("Active axial stack", upper.axial.active_stack, lower.axial.active_stack)
    row("Stator core axial", upper.axial.stator_core, lower.axial.stator_core)
    row(
        "Magnet thickness",
        upper.rotor.magnet_thickness_mm,
        lower.rotor.magnet_thickness_mm,
        nd=2,
    )
    row("Airgap (each)", upper.axial.airgap_a, lower.axial.airgap_a, nd=2)
    row("Pole pitch @ OD", upper.rotor.pole_pitch_od_mm, lower.rotor.pole_pitch_od_mm)
    row("Magnet arc @ OD", upper.rotor.magnet_arc_od_mm, lower.rotor.magnet_arc_od_mm)
    lines.append(
        f"{'Turns/coil × paths':<32} "
        f"{upper.stator.turns_per_coil:>6}×{upper.stator.parallel_paths:<3} "
        f"{lower.stator.turns_per_coil:>6}×{lower.stator.parallel_paths:<3}"
    )
    lines.append(
        f"{'I_ph rms (A)':<32} {upper.electrical.phase_current_rms_a:>10.1f} "
        f"{lower.electrical.phase_current_rms_a:>10.1f}"
    )
    lines.append(
        f"{'I per path (A)':<32} "
        f"{upper.electrical.phase_current_rms_a/upper.stator.parallel_paths:>10.1f} "
        f"{lower.electrical.phase_current_rms_a/lower.stator.parallel_paths:>10.1f}"
    )
    lines.append(
        f"{'Wire area/path (mm²)':<32} "
        f"{upper.electrical.phase_current_rms_a/upper.stator.parallel_paths/upper.geometry.current_density_a_per_mm2:>10.2f} "
        f"{lower.electrical.phase_current_rms_a/lower.stator.parallel_paths/lower.geometry.current_density_a_per_mm2:>10.2f}"
    )
    lines.append(
        f"{'Mass budget (kg)':<32} {upper.mechanical.mass_budget_kg:>10.2f} "
        f"{lower.mechanical.mass_budget_kg:>10.2f}"
    )

    lines.extend(
        [
            "",
            "--- Stator (common iron) ---",
            f"  segments:     {lower.stator.n_segments} @ "
            f"{lower.stator.segment_pitch_deg:.1f}°",
            f"  tooth/slot:   {lower.stator.tooth_width_mean_mm:.2f} / "
            f"{lower.stator.slot_opening_mean_mm:.2f} mm @ mean diameter",
            f"  coil window:  radial {lower.stator.coil_window_radial_mm:.1f} × "
            f"axial {lower.stator.coil_window_axial_mm:.1f} mm",
            f"  connection:   {lower.stator.coils_per_phase} coils/phase, "
            f"{lower.stator.parallel_paths} parallel paths",
            "",
            "--- Mechanical ---",
            f"  bearings:     {lower.mechanical.bearing_type}",
            f"  bearing bore/OD: {lower.mechanical.bearing_bore_mm:.1f} / "
            f"{lower.mechanical.bearing_od_mm:.1f} mm",
            f"  mast:         through-bore Ø{lower.mechanical.through_bore_mm:.1f}, "
            f"clearance {lower.mechanical.mast_clearance_mm:.1f} mm",
            f"  mount:        {lower.mechanical.mounting}",
            "",
            "Notes:",
        ]
    )
    for n in lower.notes:
        lines.append(f"  • {n}")
    for n in upper.notes:
        if n not in lower.notes:
            lines.append(f"  • {n}")
    return "\n".join(lines)
