"""Stator segment + coil design for the shared-OD AFPM.

YASA-style yokeless segment: SMC core with a concentrated coil wound on a
thin bobbin. 36 identical segments; phase belts use 12 coils/phase with
2 parallel paths (6 series coils × 28 turns each @ 200 V).
"""

from __future__ import annotations

from dataclasses import dataclass
from math import ceil, floor, pi

from .afpm_layout import (
    N_PHASES,
    N_STATOR_SEGMENTS,
    STATOR_CORE,
    AfpmPhysicalLayout,
)


# Magnet-wire catalog: AWG → bare diameter mm, area mm²
AWG_BARE_MM = {
    12: (2.053, 3.309),
    13: (1.828, 2.627),
    14: (1.628, 2.081),
    15: (1.450, 1.651),
    16: (1.291, 1.309),
    17: (1.151, 1.040),
    18: (1.024, 0.823),
    19: (0.912, 0.653),
    20: (0.812, 0.518),
    21: (0.723, 0.410),
    22: (0.644, 0.326),
}


@dataclass(frozen=True)
class WireChoice:
    awg: int
    bare_diameter_mm: float
    bare_area_mm2: float
    build_diameter_mm: float  # with heavy film ~1.08×
    strands: int  # 1 = single; >1 = parallel strands in hand
    copper_area_mm2: float
    current_density_a_per_mm2: float
    fits_j_limit: bool


@dataclass(frozen=True)
class SegmentCoreMm:
    """Single SMC segment solid (mm)."""

    material: str
    axial_mm: float  # flux-path length between airgaps
    radial_inner_mm: float  # r at active ID
    radial_outer_mm: float  # r at active OD
    radial_length_mm: float
    # Circumferential tooth body (constant-angle sector approximated at mean)
    tooth_width_id_mm: float
    tooth_width_mean_mm: float
    tooth_width_od_mm: float
    # Slight shoes on airgap faces to spread flux (optional land)
    shoe_overhang_each_side_mm: float
    shoe_width_mean_mm: float
    segment_pitch_deg: float
    volume_mm3: float
    mass_kg: float  # ~7.4 g/cm³ SMC


@dataclass(frozen=True)
class BobbinMm:
    """Thin insulating bobbin over the tooth body."""

    material: str
    wall_mm: float
    inner_width_mm: float  # fits over tooth mean
    inner_radial_mm: float
    inner_axial_mm: float
    outer_width_mm: float
    flange_od_side_mm: float  # flange thickness toward airgap faces
    winding_window_width_mm: float  # circumferential, each side of tooth
    winding_window_radial_mm: float
    winding_window_axial_mm: float


@dataclass(frozen=True)
class CoilWinding:
    turns: int
    wire: WireChoice
    layers_circumferential: int
    turns_per_layer_axial: int
    turns_packed: int
    copper_fill_factor: float
    window_area_mm2: float  # one side window (circ × axial); holds all turns
    copper_area_total_mm2: float
    mean_turn_length_mm: float
    coil_resistance_ohm: float  # DC @ 20°C, one coil
    path_resistance_ohm: float  # 6 series coils
    phase_resistance_ohm: float  # 2 paths parallel
    fits_window: bool
    notes: tuple[str, ...]


@dataclass(frozen=True)
class StatorCoilDesign:
    role: str
    segment: SegmentCoreMm
    bobbin: BobbinMm
    coil: CoilWinding
    n_segments: int
    coils_per_phase: int
    parallel_paths: int
    series_coils_per_path: int
    i_phase_rms_a: float
    i_path_rms_a: float
    phase_copper_loss_w: float
    stator_copper_loss_w: float  # 3 phases
    segment_mass_kg: float
    coil_copper_mass_kg: float
    bobbin_mass_kg: float
    one_segment_assembly_kg: float
    full_stator_mass_kg: float


def _pack_coil(
    build_mm: float,
    strands: int,
    turns: int,
    window_width_mm: float,
    window_axial_mm: float,
) -> tuple[int, int, float, bool]:
    """
    Pack a tooth coil: turns stack AXIALLY in columns; columns (layers)
    build circumferentially into the side window. Conductor legs run
    radially, so radial length is conductor length, not packing space.

    Returns (turns_per_layer_axial, layers_circumferential, eff_width_mm, fits).
    """
    if strands == 1:
        options = [(build_mm, build_mm)]
    elif strands == 2:
        # bundle flat along axial or along circumferential (0.92 nesting)
        options = [
            (build_mm, 2.0 * build_mm * 0.92),
            (2.0 * build_mm * 0.92, build_mm),
        ]
    else:  # 3 strands nest ~2-wide × 2-tall triangle
        options = [(2.0 * build_mm * 0.92, 2.0 * build_mm * 0.92)]

    best: tuple[int, int, float, bool] | None = None
    for eff_w, eff_h in options:
        tpl = floor(window_axial_mm / eff_h)
        if tpl < 1:
            continue
        layers = ceil(turns / tpl)
        fits = layers * eff_w <= window_width_mm + 0.05
        cand = (tpl, layers, eff_w, fits)
        if best is None or (fits and not best[3]) or (
            fits == best[3] and layers * eff_w < best[1] * best[2]
        ):
            best = cand
    return best if best is not None else (1, turns, build_mm, False)


def _pick_wire(
    i_path_a: float,
    j_limit: float,
    *,
    window_width_mm: float,
    window_axial_mm: float,
    turns: int,
) -> WireChoice:
    """
    Pick magnet wire that meets J and packs into one side window
    (which must hold ALL turns — one radial leg of each).

    Prefer single strand; else 2–3 parallel finer strands in hand.
    If nothing packs at the strict J limit, allow up to 12% over
    (short-duty; the mission transient thermal check is the gate).
    """

    def try_config(awg: int, strands: int, need_mm2: float) -> WireChoice | None:
        dia, area = AWG_BARE_MM[awg]
        cu = strands * area
        if cu + 1e-9 < need_mm2:
            return None
        build = dia * 1.08
        _, _, _, fits = _pack_coil(
            build, strands, turns, window_width_mm, window_axial_mm
        )
        if not fits:
            return None
        j_actual = i_path_a / cu
        return WireChoice(
            awg=awg,
            bare_diameter_mm=dia,
            bare_area_mm2=area,
            build_diameter_mm=build,
            strands=strands,
            copper_area_mm2=cu,
            current_density_a_per_mm2=j_actual,
            fits_j_limit=j_actual <= j_limit * 1.001,
        )

    for relax in (1.0, 1.12):
        need = i_path_a / (j_limit * relax)
        for strands in (1, 2, 3):
            hits: list[WireChoice] = []
            for awg in sorted(AWG_BARE_MM.keys()):
                w = try_config(awg, strands, need)
                if w is not None:
                    hits.append(w)
            if hits:
                # Finest wire (least copper) that still meets the area floor
                return min(hits, key=lambda c: c.copper_area_mm2)

    # Last resort: largest single wire that packs, regardless of J
    for awg in sorted(AWG_BARE_MM.keys()):
        w = try_config(awg, 1, 0.0)
        if w is not None:
            return w
    dia, area = AWG_BARE_MM[22]
    return WireChoice(
        awg=22,
        bare_diameter_mm=dia,
        bare_area_mm2=area,
        build_diameter_mm=dia * 1.08,
        strands=1,
        copper_area_mm2=area,
        current_density_a_per_mm2=i_path_a / area,
        fits_j_limit=False,
    )


def design_segment_core(layout: AfpmPhysicalLayout) -> SegmentCoreMm:
    r = layout.radial
    s = layout.stator
    ri = r.id_active / 2.0
    ro = r.od_active / 2.0
    pitch = s.segment_pitch_deg * pi / 180.0
    # Tooth-light split (0.48) to open coil windows; arc length = r·θ
    tooth_frac = 0.48
    w_id = ri * pitch * tooth_frac
    w_od = ro * pitch * tooth_frac
    w_mean = 0.5 * (ri + ro) * pitch * tooth_frac
    shoe = 0.35
    axial = s.coil_window_axial_mm
    radial = r.radial_build
    area = 0.5 * (w_id + w_od) * radial
    vol = area * axial
    rho = 7.4e-6  # kg/mm³
    return SegmentCoreMm(
        material=STATOR_CORE,
        axial_mm=axial,
        radial_inner_mm=ri,
        radial_outer_mm=ro,
        radial_length_mm=radial,
        tooth_width_id_mm=round(w_id, 2),
        tooth_width_mean_mm=round(w_mean, 2),
        tooth_width_od_mm=round(w_od, 2),
        shoe_overhang_each_side_mm=shoe,
        shoe_width_mean_mm=round(w_mean + 2.0 * shoe, 2),
        segment_pitch_deg=s.segment_pitch_deg,
        volume_mm3=round(vol, 1),
        mass_kg=round(vol * rho, 4),
    )


def design_bobbin(segment: SegmentCoreMm, layout: AfpmPhysicalLayout) -> BobbinMm:
    wall = 0.25
    flange = 0.3
    # Inter-tooth gap at mean radius (arc = r·θ); adjacent coils split the
    # slot — each side window gets ~0.97 × half-gap minus the bobbin wall
    mean_r = 0.5 * (segment.radial_inner_mm + segment.radial_outer_mm)
    pitch_mm = mean_r * (segment.segment_pitch_deg * pi / 180.0)
    gap_mm = pitch_mm - segment.tooth_width_mean_mm
    win_w = max(0.97 * 0.5 * gap_mm - wall, 1.0)
    win_r = layout.stator.coil_window_radial_mm - 2.0 * wall
    win_a = layout.stator.coil_window_axial_mm - 2.0 * flange
    return BobbinMm(
        material="PET_or_Nomex_410",
        wall_mm=wall,
        inner_width_mm=round(segment.tooth_width_mean_mm + 0.1, 2),
        inner_radial_mm=round(segment.radial_length_mm - 1.0, 2),
        inner_axial_mm=round(segment.axial_mm + 0.05, 2),
        outer_width_mm=round(segment.tooth_width_mean_mm + 2.0 * wall, 2),
        flange_od_side_mm=flange,
        winding_window_width_mm=round(win_w, 2),
        winding_window_radial_mm=round(win_r, 2),
        winding_window_axial_mm=round(win_a, 2),
    )


def design_coil(
    layout: AfpmPhysicalLayout,
    segment: SegmentCoreMm,
    bobbin: BobbinMm,
) -> CoilWinding:
    turns = layout.stator.turns_per_coil
    i_path = layout.electrical.phase_current_rms_a / layout.stator.parallel_paths
    j_lim = layout.geometry.current_density_a_per_mm2
    wire = _pick_wire(
        i_path,
        j_lim,
        window_width_mm=bobbin.winding_window_width_mm,
        window_axial_mm=bobbin.winding_window_axial_mm,
        turns=turns,
    )

    turns_per_layer, layers, eff_w, pack_ok = _pack_coil(
        wire.build_diameter_mm,
        wire.strands,
        turns,
        bobbin.winding_window_width_mm,
        bobbin.winding_window_axial_mm,
    )
    packed = turns_per_layer * layers
    # One side window holds ALL turns (one radial leg of each)
    win_area = bobbin.winding_window_width_mm * bobbin.winding_window_axial_mm
    cu_area = turns * wire.copper_area_mm2
    fill = cu_area / win_area if win_area > 0 else 9.0
    fits = pack_ok and fill <= 0.65

    # Turn wraps the tooth in the r-θ plane: 2×(radial + tooth width)
    # + corner build-out at mean layer + lead allowance
    buildout = bobbin.wall_mm + 0.5 * layers * eff_w
    mtl = (
        2.0 * (segment.radial_length_mm + segment.tooth_width_mean_mm)
        + 2.0 * pi * buildout
        + 8.0
    )
    r_ohm_per_mm = 1.724e-5 / wire.copper_area_mm2
    r_coil = r_ohm_per_mm * mtl * turns
    coils_per_path = layout.stator.coils_per_phase // layout.stator.parallel_paths
    r_path = r_coil * coils_per_path
    r_phase = r_path / layout.stator.parallel_paths

    notes = [
        f"AWG {wire.awg}"
        + (f" ×{wire.strands} strands in hand" if wire.strands > 1 else "")
        + f", build Ø{wire.build_diameter_mm:.3f} mm",
        f"Pack {turns} turns ≈ {layers} circ. layers × "
        f"{turns_per_layer} axial turns/layer",
        f"Side window {bobbin.winding_window_width_mm:.2f} (circ) × "
        f"{bobbin.winding_window_axial_mm:.1f} (ax) mm",
        "Coil spans one segment; phases alternate around the machine",
    ]
    if not fits:
        notes.append("WARNING: winding may not fit — reduce AWG or turns/path")

    return CoilWinding(
        turns=turns,
        wire=wire,
        layers_circumferential=int(layers),
        turns_per_layer_axial=int(turns_per_layer),
        turns_packed=int(packed),
        copper_fill_factor=float(fill),
        window_area_mm2=float(win_area),
        copper_area_total_mm2=float(cu_area),
        mean_turn_length_mm=float(mtl),
        coil_resistance_ohm=float(r_coil),
        path_resistance_ohm=float(r_path),
        phase_resistance_ohm=float(r_phase),
        fits_window=bool(fits),
        notes=tuple(notes),
    )


def design_stator_coil(layout: AfpmPhysicalLayout) -> StatorCoilDesign:
    segment = design_segment_core(layout)
    bobbin = design_bobbin(segment, layout)
    coil = design_coil(layout, segment, bobbin)

    i_ph = layout.electrical.phase_current_rms_a
    i_path = i_ph / layout.stator.parallel_paths
    # phase loss = I² R_phase; stator = 3 × that
    p_one_phase = (i_ph**2) * coil.phase_resistance_ohm
    p_stator = 3.0 * p_one_phase

    # Copper mass one coil
    cu_vol_mm3 = coil.copper_area_total_mm2 * coil.mean_turn_length_mm
    cu_mass = cu_vol_mm3 * 8.96e-6
    bobbin_vol = (
        2.0
        * bobbin.wall_mm
        * (bobbin.inner_radial_mm + bobbin.inner_axial_mm)
        * bobbin.inner_width_mm
    )  # crude
    bobbin_mass = bobbin_vol * 1.4e-6  # PET ~

    one_asm = segment.mass_kg + cu_mass + bobbin_mass
    full = one_asm * N_STATOR_SEGMENTS

    return StatorCoilDesign(
        role=layout.role,
        segment=segment,
        bobbin=bobbin,
        coil=coil,
        n_segments=N_STATOR_SEGMENTS,
        coils_per_phase=layout.stator.coils_per_phase,
        parallel_paths=layout.stator.parallel_paths,
        series_coils_per_path=layout.stator.coils_per_phase
        // layout.stator.parallel_paths,
        i_phase_rms_a=float(i_ph),
        i_path_rms_a=float(i_path),
        phase_copper_loss_w=float(p_one_phase),
        stator_copper_loss_w=float(p_stator),
        segment_mass_kg=segment.mass_kg,
        coil_copper_mass_kg=float(cu_mass),
        bobbin_mass_kg=float(bobbin_mass),
        one_segment_assembly_kg=float(one_asm),
        full_stator_mass_kg=float(full),
    )


def ascii_segment_sketch(design: StatorCoilDesign) -> str:
    s = design.segment
    b = design.bobbin
    c = design.coil
    return "\n".join(
        [
            f"Segment + coil sketch — {design.role} (mean section, mm)",
            "",
            "          airgap face (OD)",
            "    +--------- shoe ---------+",
            "    |      SMC SEGMENT       |",
            f"    |   tooth≈{s.tooth_width_mean_mm:.1f} wide     |  axial={s.axial_mm:.1f}",
            "    |  +--+         +--+     |",
            "    |  |Cu|  iron  |Cu|     |  Cu windows each side",
            f"    |  |  |←{b.winding_window_width_mm:.1f}→|  |     |  axial wind={b.winding_window_axial_mm:.1f}",
            "    |  +--+         +--+     |",
            "    +-------------------------+",
            "          airgap face (ID)",
            "",
            f"  Coil: {c.turns} turns, AWG {c.wire.awg}"
            + (f"×{c.wire.strands}" if c.wire.strands > 1 else ""),
            f"  Pack: {c.layers_circumferential} circ. layers × "
            f"{c.turns_per_layer_axial} turns/layer axial",
            f"  Fill: {c.copper_fill_factor:.0%} copper in side window "
            f"[{'OK' if c.fits_window else 'CHECK'}]",
        ]
    )


def format_stator_coil_report(
    upper: StatorCoilDesign,
    lower: StatorCoilDesign,
) -> str:
    lines = [
        "=== Stator segment + coil design ===",
        f"Common iron: {N_STATOR_SEGMENTS}× {STATOR_CORE} segments, "
        f"{N_PHASES}-phase concentrated",
        f"Winding: {lower.coils_per_phase} coils/phase, "
        f"{lower.parallel_paths} parallel paths × "
        f"{lower.series_coils_per_path} series coils",
        "",
        ascii_segment_sketch(lower),
        "",
        "--- Segment core (identical U/L) ---",
        f"  Radial span:     {lower.segment.radial_inner_mm:.1f} → "
        f"{lower.segment.radial_outer_mm:.1f} mm "
        f"(length {lower.segment.radial_length_mm:.1f} mm)",
        f"  Axial (flux):    {lower.segment.axial_mm:.1f} mm",
        f"  Tooth width:     ID {lower.segment.tooth_width_id_mm:.2f} / "
        f"mean {lower.segment.tooth_width_mean_mm:.2f} / "
        f"OD {lower.segment.tooth_width_od_mm:.2f} mm",
        f"  Shoe width mean: {lower.segment.shoe_width_mean_mm:.2f} mm "
        f"(+{lower.segment.shoe_overhang_each_side_mm:.1f} each side)",
        f"  Pitch:           {lower.segment.segment_pitch_deg:.1f}°",
        f"  Mass/segment:    {lower.segment.mass_kg*1000:.1f} g",
        "",
        "--- Bobbin ---",
        f"  Material:        {lower.bobbin.material}, wall {lower.bobbin.wall_mm:.1f} mm",
        f"  Inner pocket:    W {lower.bobbin.inner_width_mm:.2f} × "
        f"R {lower.bobbin.inner_radial_mm:.1f} × "
        f"A {lower.bobbin.inner_axial_mm:.2f} mm",
        f"  Wind window/side: {lower.bobbin.winding_window_width_mm:.2f} "
        f"(circ) × {lower.bobbin.winding_window_radial_mm:.1f} (rad) × "
        f"{lower.bobbin.winding_window_axial_mm:.1f} (ax) mm",
        "",
        "--- Coil / wire ---",
        f"{'Item':<28} {'Upper':>10} {'Lower':>10}",
        "-" * 50,
        f"{'Turns/coil':<28} {upper.coil.turns:>10d} {lower.coil.turns:>10d}",
        f"{'AWG':<28} {upper.coil.wire.awg:>10d} {lower.coil.wire.awg:>10d}",
        f"{'Wire build Ø (mm)':<28} {upper.coil.wire.build_diameter_mm:>10.3f} "
        f"{lower.coil.wire.build_diameter_mm:>10.3f}",
        f"{'Cu area/path (mm²)':<28} {upper.coil.wire.copper_area_mm2:>10.3f} "
        f"{lower.coil.wire.copper_area_mm2:>10.3f}",
        f"{'J (A/mm²)':<28} {upper.coil.wire.current_density_a_per_mm2:>10.1f} "
        f"{lower.coil.wire.current_density_a_per_mm2:>10.1f}",
        f"{'I_path rms (A)':<28} {upper.i_path_rms_a:>10.1f} {lower.i_path_rms_a:>10.1f}",
        f"{'Cu fill (side window)':<28} {upper.coil.copper_fill_factor:>9.0%} "
        f"{lower.coil.copper_fill_factor:>9.0%}",
        f"{'Fits window':<28} {str(upper.coil.fits_window):>10} "
        f"{str(lower.coil.fits_window):>10}",
        f"{'R_coil DC (mΩ)':<28} {upper.coil.coil_resistance_ohm*1e3:>10.1f} "
        f"{lower.coil.coil_resistance_ohm*1e3:>10.1f}",
        f"{'R_phase DC (mΩ)':<28} {upper.coil.phase_resistance_ohm*1e3:>10.1f} "
        f"{lower.coil.phase_resistance_ohm*1e3:>10.1f}",
        f"{'Stator Cu loss (W)':<28} {upper.stator_copper_loss_w:>10.1f} "
        f"{lower.stator_copper_loss_w:>10.1f}",
        f"{'Cu mass/coil (g)':<28} {upper.coil_copper_mass_kg*1e3:>10.1f} "
        f"{lower.coil_copper_mass_kg*1e3:>10.1f}",
        f"{'Segment asm (g)':<28} {upper.one_segment_assembly_kg*1e3:>10.1f} "
        f"{lower.one_segment_assembly_kg*1e3:>10.1f}",
        f"{'Full stator (kg)':<28} {upper.full_stator_mass_kg:>10.2f} "
        f"{lower.full_stator_mass_kg:>10.2f}",
        "",
        "Coil notes (lower):",
    ]
    for n in lower.coil.notes:
        lines.append(f"  • {n}")
    if upper.coil.wire.awg != lower.coil.wire.awg:
        lines.append(
            f"  • Upper uses AWG {upper.coil.wire.awg} "
            f"(lower loading J={upper.coil.wire.current_density_a_per_mm2:.1f})"
        )
    lines.extend(
        [
            "",
            "Build sequence (one segment) — standard shop processes only:",
            "  1. CNC-machine segment from SMC prototyping block stock "
            "(e.g. Somaloy 700HR 5P blocks; carbide tooling, 3-axis)",
            "  2. Slip-on bobbin (SLS nylon or machined PET); cement if needed",
            "  3. Hand/lathe-wind coil (2×AWG19 in hand, single axial column); "
            "terminate to phase bus rings",
            "  4. Pot with filled epoxy (room-temp vacuum optional, not required)",
            "  5. Bond 36 segments into Al outer band with locating pockets",
        ]
    )
    return "\n".join(lines)


def design_twin_stator_coils(
    upper_layout: AfpmPhysicalLayout,
    lower_layout: AfpmPhysicalLayout,
) -> tuple[StatorCoilDesign, StatorCoilDesign]:
    return design_stator_coil(upper_layout), design_stator_coil(lower_layout)
