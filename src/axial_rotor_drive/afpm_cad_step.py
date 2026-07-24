"""STEP assembly export of the shared-OD AFPM for Onshape import.

Kinematics (YASA-like NS dual-rotor):
  * rotating — hub sleeve joins both magnet carriers at the ID; prop flange
  * stationary — 36 SMC segments, housing band, endbells, duplex bearings,
    mast carrier flange (stator reaction)

``export_afpm_onshape_pack`` writes fused ``*_stationary.step`` /
``*_rotating.step`` (one solid each) plus a multi-part ``*_full.step``.
Import the two fused files into an Onshape Assembly and add a Revolute mate.

Requires optional dependency ``cadquery`` (OCP).
"""

from __future__ import annotations

from math import cos, radians, sin
from pathlib import Path
from typing import Any

from .afpm_layout import AfpmPhysicalLayout
from .afpm_rotor_flange import RotorFlangeDesign, design_rotor_flange
from .afpm_stator_coil import design_segment_core


def _require_cadquery():
    try:
        import cadquery as cq
        from cadquery import Color, Location, Vector
    except ImportError as e:
        raise ImportError(
            "STEP export requires cadquery (and OCP). "
            "Install with: pip install 'axial-rotor-drive[cad]' "
            "or: pip install cadquery cadquery-ocp"
        ) from e
    return cq, Color, Location, Vector


def _annular_sector(
    cq: Any,
    *,
    od: float,
    id_: float,
    arc_deg: float,
    thickness: float,
    start_deg: float = 0.0,
):
    """Planform annular sector extruded along +Z from z=0."""
    if thickness <= 0 or od <= id_ or arc_deg <= 0:
        raise ValueError("invalid annular sector dimensions")
    r_o, r_i = od / 2.0, id_ / 2.0
    a0 = radians(start_deg)
    a1 = radians(start_deg + arc_deg)
    am = radians(start_deg + arc_deg / 2.0)

    def p(r: float, a: float) -> tuple[float, float]:
        return (r * cos(a), r * sin(a))

    return (
        cq.Workplane("XY")
        .moveTo(*p(r_i, a0))
        .lineTo(*p(r_o, a0))
        .threePointArc(p(r_o, am), p(r_o, a1))
        .lineTo(*p(r_i, a1))
        .threePointArc(p(r_i, am), p(r_i, a0))
        .close()
        .extrude(thickness)
    )


def _tube(cq: Any, *, od: float, id_: float, length: float):
    return (
        cq.Workplane("XY")
        .circle(od / 2.0)
        .circle(id_ / 2.0)
        .extrude(length)
    )


def _disk(cq: Any, *, od: float, id_: float, thickness: float):
    return _tube(cq, od=od, id_=id_, length=thickness)


def _flange_with_holes(
    cq: Any,
    *,
    od: float,
    id_: float,
    thickness: float,
    pcd: float,
    n_holes: int,
    hole_d: float,
    start_angle_deg: float = 0.0,
):
    """Annular flange with bolt circle. PCD must satisfy id_ < PCD < od."""
    if not (id_ < pcd < od):
        raise ValueError(
            f"bolt PCD {pcd} mm must lie between flange ID {id_} and OD {od}"
        )
    solid = _disk(cq, od=od, id_=id_, thickness=thickness)
    if hole_d > 0 and n_holes > 0:
        # Workplane on the +Z face (part-local), not world origin
        solid = (
            solid.faces(">Z")
            .workplane(centerOption="CenterOfMass")
            .polarArray(pcd / 2.0, start_angle_deg, 360, n_holes)
            .hole(hole_d)
        )
    return solid


def build_afpm_kinematic_assemblies(
    layout: AfpmPhysicalLayout,
    rotor: RotorFlangeDesign | None = None,
    *,
    include_all_magnets: bool = True,
    include_all_segments: bool = True,
    mast_length_mm: float = 80.0,
) -> tuple[Any, Any, Any]:
    """
    Build CadQuery assemblies for one motor (shared-OD geometry).

    Returns ``(root, stationary, rotating)``.

    Coordinate system (mm): Z along mast, origin at stator mid-plane.
    Rotor disk A / prop at −Z; disk B / mast carrier at +Z.

    NS pairing: at each pole index, disk-A and disk-B magnets have opposite
    face colors so flux crosses the yokeless stator axially.
    """
    cq, Color, Location, Vector = _require_cadquery()

    if rotor is None:
        rotor = design_rotor_flange(layout)

    r = layout.radial
    a = layout.axial
    seg = design_segment_core(layout)
    mag = rotor.disk.magnet
    car = rotor.disk.carrier
    hub = rotor.hub
    mast = rotor.mast_carrier
    mech = layout.mechanical

    s = a.stator_core
    gap = a.airgap_a
    hm = mag.thickness_mm
    hc = car.thickness_mm
    prop_t = hub.prop_flange_thickness_mm
    end_t = a.endbell_a
    brg_h = a.bearing_stack / 2.0
    # Rotating ↔ stationary face clearance (airgap mate is separate)
    clear = 1.0

    # Magnet faces toward stator: disk A (−Z), disk B (+Z)
    z_mag_a0 = -s / 2.0 - gap - hm
    z_car_a0 = z_mag_a0 - hc
    z_mag_b0 = s / 2.0 + gap
    z_car_b0 = z_mag_b0 + hm

    # Hub / bearing radial stack (must not intersect as solids):
    #   hub OD < bearing ID < bearing OD < carrier ID
    brg_od = min(mech.bearing_od_mm, car.id_mm - 1.5)
    brg_id = min(mech.bearing_bore_mm, brg_od - 4.0)
    hub_od = min(hub.od_mm, brg_id - 0.25, car.id_mm - 0.1)
    hub_bore = min(hub.bore_mm, hub_od - 3.0)
    # Carriers land on hub (CAD clearance fit; real part is press)
    carrier_id = hub_od + 0.05

    # Endbell through-bore clears hub; outer race seats outside bearing OD
    end_id = max(r.id_bore, hub_od + 1.5, brg_od + 0.3)

    # Axial stack −Z → +Z:
    #   prop flange | clear | endbell | bearing | clear | carrier+mag | …
    z_brg_a0 = z_car_a0 - clear - brg_h
    z_end_a0 = z_brg_a0 - end_t
    z_prop0 = z_end_a0 - clear - prop_t

    z_brg_b0 = z_car_b0 + hc + clear
    z_end_b0 = z_brg_b0 + brg_h
    # mast flange after endbell B

    col_al = Color(0.72, 0.72, 0.75, 1.0)
    col_mag_n = Color(0.15, 0.35, 0.85, 1.0)  # blue = N
    col_mag_s = Color(0.85, 0.18, 0.18, 1.0)  # red = S
    col_smc = Color(0.32, 0.32, 0.36, 1.0)
    col_hous = Color(0.50, 0.55, 0.60, 1.0)
    col_mast = Color(0.40, 0.40, 0.43, 1.0)
    col_brg = Color(0.22, 0.22, 0.25, 1.0)
    col_ring = Color(0.42, 0.42, 0.46, 1.0)

    root = cq.Assembly(name=f"afpm_{layout.role}")
    stationary = cq.Assembly(name="stationary")
    rotating = cq.Assembly(name="rotating")

    # ----- Stationary: 36 SMC segments + outer band -----
    n_seg = layout.stator.n_segments
    pitch = layout.stator.segment_pitch_deg
    tooth_arc = pitch * (
        seg.tooth_width_mean_mm
        / (seg.tooth_width_mean_mm + layout.stator.slot_opening_mean_mm)
    )
    seg_ids = range(n_seg) if include_all_segments else [0]
    for i in seg_ids:
        start = i * pitch - tooth_arc / 2.0
        tooth = _annular_sector(
            cq,
            od=r.od_active,
            id_=r.id_active,
            arc_deg=tooth_arc,
            thickness=s,
            start_deg=start,
        ).translate((0, 0, -s / 2.0))
        stationary.add(tooth, name=f"stator_seg_{i:02d}", color=col_smc)

    # Thin OD band ties segments to housing (stator carrier ring)
    band_t = 2.0
    stator_band = _tube(
        cq,
        od=r.od_active + band_t,
        id_=r.od_active - 0.05,
        length=s,
    ).translate((0, 0, -s / 2.0))
    stationary.add(stator_band, name="stator_od_band", color=col_ring)

    # Housing: stator axial only — keep clear of magnet/carrier envelopes
    hous_len = s + 2.0
    housing = _tube(
        cq,
        od=r.od_housing,
        id_=r.od_active + band_t + 0.4,
        length=hous_len,
    ).translate((0, 0, -hous_len / 2.0))
    stationary.add(housing, name="housing_band", color=col_hous)

    # Simple axial fins (stationary visual cue — not a rotor can)
    fin_h = mech.fin_height_mm
    fin_t = 1.2
    fin_count = min(mech.fin_count_hint, 18)
    for i in range(fin_count):
        ang = i * (360.0 / fin_count)
        fin = (
            cq.Workplane("XY")
            .box(fin_h, fin_t, hous_len, centered=(False, True, True))
            .translate((r.od_housing / 2.0 - 0.1, 0, 0))
            .rotate((0, 0, 0), (0, 0, 1), ang)
        )
        stationary.add(fin, name=f"housing_fin_{i:02d}", color=col_hous)

    # Endbells — ID clears rotating hub
    end_a = _disk(
        cq, od=r.od_housing, id_=end_id, thickness=end_t
    ).translate((0, 0, z_end_a0))
    stationary.add(end_a, name="endbell_prop_side", color=col_al)

    end_b = _disk(
        cq, od=r.od_housing, id_=end_id, thickness=a.endbell_b
    ).translate((0, 0, z_end_b0))
    stationary.add(end_b, name="endbell_mast_side", color=col_al)

    # Duplex bearings in the axial pockets between endbells and carriers
    brg_a = _tube(cq, od=brg_od, id_=brg_id, length=brg_h).translate(
        (0, 0, z_brg_a0)
    )
    brg_b = _tube(cq, od=brg_od, id_=brg_id, length=brg_h).translate(
        (0, 0, z_brg_b0)
    )
    stationary.add(brg_a, name="bearing_prop_side", color=col_brg)
    stationary.add(brg_b, name="bearing_mast_side", color=col_brg)

    # Mast carrier: collar + 6× M4 flange (stator reaction to mast)
    z_mast0 = z_end_b0 + a.endbell_b
    collar = _tube(
        cq,
        od=mast.collar_od_mm,
        id_=mast.collar_id_mm,
        length=mast.collar_length_mm,
    ).translate((0, 0, z_mast0))
    stationary.add(collar, name="mast_collar", color=col_al)

    # Register spigot into endbell bore (clearance fit)
    spigot_od = min(mast.register_spigot_od_mm, end_id - 0.4)
    spigot = _tube(
        cq,
        od=spigot_od,
        id_=mast.collar_od_mm,
        length=mast.register_spigot_length_mm,
    ).translate((0, 0, z_mast0 - mast.register_spigot_length_mm))
    stationary.add(spigot, name="mast_register_spigot", color=col_al)

    mast_flange = _flange_with_holes(
        cq,
        od=mast.flange_od_mm,
        id_=mast.collar_od_mm,
        thickness=mast.flange_thickness_mm,
        pcd=mast.pcd_mm,
        n_holes=mast.n_bolts,
        hole_d=4.3,
    ).translate((0, 0, z_mast0))
    stationary.add(mast_flange, name="mast_flange_6xM4", color=col_al)

    mast_tube = _tube(
        cq,
        od=mast.mast_od_mm,
        id_=max(mast.mast_od_mm - 3.0, 1.0),
        length=mast_length_mm,
    ).translate((0, 0, z_mast0 - mast_length_mm / 3.0))
    stationary.add(mast_tube, name="mast_stub", color=col_mast)

    # ----- Rotating: hub joins both carriers; magnets NS-paired -----
    n_mag = mag.n_per_disk
    pole_pitch = 360.0 / n_mag
    mag_ids = range(n_mag) if include_all_magnets else [0]

    # Hub from prop flange through both carriers (clears bearing ID)
    z_hub0 = z_prop0
    z_hub1 = z_car_b0 + hc
    hub_len = z_hub1 - z_hub0
    hub_tube = _tube(
        cq, od=hub_od, id_=hub_bore, length=hub_len
    ).translate((0, 0, z_hub0))
    rotating.add(hub_tube, name="hub_sleeve", color=col_al)

    # Prop flange entirely −Z of endbell A (no axial overlap)
    prop = _flange_with_holes(
        cq,
        od=hub.prop_flange_od_mm,
        id_=hub_od,
        thickness=prop_t,
        pcd=hub.prop_pcd_mm,
        n_holes=hub.prop_n_bolts,
        hole_d=5.2,
    ).translate((0, 0, z_prop0))
    rotating.add(prop, name="prop_flange_6xM5", color=col_al)

    for disk_name, z_m0, z_c0, invert_polarity in (
        ("a", z_mag_a0, z_car_a0, False),  # even index → N (blue)
        ("b", z_mag_b0, z_car_b0, True),  # NS: invert so opposite faces stator
    ):
        carrier = _disk(
            cq, od=car.od_mm, id_=carrier_id, thickness=hc
        ).translate((0, 0, z_c0))
        rotating.add(carrier, name=f"carrier_{disk_name}", color=col_al)

        for i in mag_ids:
            start = i * pole_pitch - mag.arc_deg / 2.0
            sector = _annular_sector(
                cq,
                od=mag.od_mm,
                id_=mag.id_mm,
                arc_deg=mag.arc_deg,
                thickness=hm,
                start_deg=start,
            ).translate((0, 0, z_m0))
            # Circumferential alternate; disk B inverted → NS axial pair
            north = (i % 2 == 0) ^ invert_polarity
            col = col_mag_n if north else col_mag_s
            pol = "N" if north else "S"
            rotating.add(
                sector,
                name=f"magnet_{disk_name}_{i:02d}_{pol}",
                color=col,
            )

    root.add(stationary, name="stationary", loc=Location(Vector(0, 0, 0)))
    root.add(rotating, name="rotating", loc=Location(Vector(0, 0, 0)))
    return root, stationary, rotating


def build_afpm_step_assembly(
    layout: AfpmPhysicalLayout,
    rotor: RotorFlangeDesign | None = None,
    **kwargs: Any,
) -> Any:
    """Return the root CadQuery assembly (stationary + rotating children)."""
    root, _stationary, _rotating = build_afpm_kinematic_assemblies(
        layout, rotor, **kwargs
    )
    return root


def _save_step(assy: Any, path: Path, *, mode: str = "default") -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if hasattr(assy, "export"):
        assy.export(str(path), "STEP", mode=mode)
    else:
        assy.save(str(path), "STEP", mode=mode)
    return path


def _save_fused_solid(assy: Any, path: Path, solid_name: str) -> Path:
    """Fuse an assembly to one solid STEP (Onshape → one Part Studio body)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    # CadQuery fused STEP collapses the subassembly to a single product
    return _save_step(assy, path, mode="fused")


ONSHAPE_IMPORT_NOTES = """\
Onshape import (kinematics)

The full multi-part STEP often lands as one Part Studio if you enable
"Combine to a single Part Studio" / flatten. For a revolute joint, use the
fused kinematic solids instead:

  1. Import  {base}_stationary.step   → one solid (stator, housing, mast…)
  2. Import  {base}_rotating.step     → one solid (hub, carriers, magnets…)
  3. Create Assembly → Insert both Part Studios (Fixed: stationary)
  4. Mate → Revolute: select cylindrical faces of hub bore / mast (Z axis)
  5. Magnets are already fused inside the rotating solid

Do NOT check "Import file to Part Studios only (flatten)" on the full
assembly if you want Assembly tabs. Prefer:

  Import → "Import to a single document" (preserve assembly structure)

Full exploded part tree (edit magnets individually):
  {base}_full.step  with preserve-structure import (not flatten).
"""


def export_afpm_step(
    path: str | Path,
    layout: AfpmPhysicalLayout,
    rotor: RotorFlangeDesign | None = None,
    **kwargs: Any,
) -> Path:
    """Write full multi-part STEP assembly (may flatten in Onshape if mis-imported)."""
    path = Path(path)
    root, _s, _r = build_afpm_kinematic_assemblies(layout, rotor, **kwargs)
    return _save_step(root, path, mode="default")


def export_afpm_onshape_pack(
    path: str | Path,
    layout: AfpmPhysicalLayout,
    rotor: RotorFlangeDesign | None = None,
    **kwargs: Any,
) -> dict[str, Path]:
    """
    Write an Onshape-friendly STEP pack next to ``path``.

    If ``path`` is a .step file, files share its stem in the same directory.
    If ``path`` is a directory, uses basename ``afpm_{role}``.

    Returns paths for: full, stationary, rotating, notes.
    """
    path = Path(path)
    if path.suffix.lower() in {".step", ".stp"}:
        out_dir = path.parent
        base = path.stem
    else:
        out_dir = path
        out_dir.mkdir(parents=True, exist_ok=True)
        base = f"afpm_{layout.role}"

    root, stationary, rotating = build_afpm_kinematic_assemblies(
        layout, rotor, **kwargs
    )
    paths: dict[str, Path] = {
        "full": _save_step(root, out_dir / f"{base}_full.step", mode="default"),
        "stationary": _save_fused_solid(
            stationary, out_dir / f"{base}_stationary.step", f"{base}_stationary"
        ),
        "rotating": _save_fused_solid(
            rotating, out_dir / f"{base}_rotating.step", f"{base}_rotating"
        ),
    }
    notes = out_dir / f"{base}_ONSHAPE.txt"
    notes.write_text(ONSHAPE_IMPORT_NOTES.format(base=base))
    paths["notes"] = notes
    if path.suffix.lower() in {".step", ".stp"}:
        paths["legacy"] = _save_step(root, path, mode="default")
    return paths


def export_twin_step(
    out_dir: str | Path,
    upper_layout: AfpmPhysicalLayout,
    lower_layout: AfpmPhysicalLayout,
    *,
    basename: str = "afpm",
) -> tuple[Path, Path]:
    """Export Onshape packs for upper and lower; return full STEP paths."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    up_r = design_rotor_flange(upper_layout)
    lo_r = design_rotor_flange(lower_layout)
    p_up = export_afpm_onshape_pack(
        out_dir / f"{basename}_upper.step", upper_layout, up_r
    )
    p_lo = export_afpm_onshape_pack(
        out_dir / f"{basename}_lower.step", lower_layout, lo_r
    )
    return p_up["full"], p_lo["full"]
