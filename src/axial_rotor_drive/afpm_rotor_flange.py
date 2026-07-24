"""Rotor magnet disk + mast carrier / flange for the shared-OD AFPM.

Dual-rotor NS stack: two steel yoke carriers with bonded N42SH sector
magnets (the disks are the magnetic return path and must be steel), joined
by a rotating Al hub sleeve that rides thin-section bearings around the
coaxial mast. Stator reaction torque goes through the housing endbell into a
mast-mounted carrier flange (6× M4), matching MechanicalInterface.mounting.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import pi, radians, sin

from .afpm_layout import (
    HUB_MATERIAL,
    MAGNET_GRADE,
    MAGNET_RETENTION,
    ROTOR_CARRIER,
    AfpmPhysicalLayout,
)


# Densities kg/mm³
_RHO_NDFEB = 7.5e-6
_RHO_AL7075 = 2.81e-6
_RHO_STEEL = 7.85e-6
_RHO_WRAP = 1.8e-6  # CFRP hoop

# Fastener / flange freezes (from mounting string)
N_MOUNT_BOLTS = 6
MOUNT_BOLT = "M4"
MOUNT_PCD_MM = 70.0
PROP_BOLTS = 6
PROP_BOLT = "M5"
# Prop PCD is sized from hub OD in design_rotor_hub (must clear hub tube)
PROP_PCD_CLEARANCE_MM = 14.0  # PCD ≈ hub_OD + this (M5 head land)
PROP_FLANGE_RADIAL_MM = 16.0  # flange OD ≈ PCD + this


@dataclass(frozen=True)
class MagnetSectorMm:
    """One trapezoidal/sector NdFeB piece (identical U/L)."""

    grade: str
    n_per_disk: int
    thickness_mm: float
    od_mm: float
    id_mm: float
    arc_deg: float
    chord_od_mm: float
    chord_id_mm: float
    radial_length_mm: float
    volume_mm3: float
    mass_kg: float


@dataclass(frozen=True)
class RotorCarrierDiskMm:
    """Steel yoke carrier disk behind one magnet face.

    One waterjet blank + lathe part: full yoke thickness under the magnet
    annulus, faced down to a thin web inboard that reaches the hub sleeve
    (bolted/keyed there). No separate flange parts.
    """

    material: str
    od_mm: float
    id_mm: float  # bore of the yoke-thickness annulus
    thickness_mm: float
    web_id_mm: float  # web bore (lands on hub OD)
    web_thickness_mm: float
    magnet_pocket_depth_mm: float  # 0 = face-bond; >0 recessed
    hub_land_od_mm: float
    hub_land_id_mm: float
    volume_mm3: float
    mass_kg: float


@dataclass(frozen=True)
class MagnetRetention:
    method: str
    wrap_thickness_mm: float
    wrap_width_mm: float
    wrap_mass_kg_per_disk: float
    adhesive: str
    tip_speed_mps: float
    tip_centrifugal_stress_mpa: float  # order-of-magnitude bond check
    retention_ok: bool


@dataclass(frozen=True)
class RotorHubMm:
    """Rotating sleeve joining both magnet disks + prop flange."""

    material: str
    bore_mm: float  # clears mast / bearing ID
    od_mm: float
    length_mm: float  # spans both disks + stator package active
    bearing_seat_od_mm: float
    bearing_seat_width_mm: float
    prop_flange_od_mm: float
    prop_flange_thickness_mm: float
    prop_bolt: str
    prop_n_bolts: int
    prop_pcd_mm: float
    mass_kg: float


@dataclass(frozen=True)
class MastCarrierFlangeMm:
    """Stationary collar on mast; bolts to motor housing endbell."""

    material: str
    mast_od_mm: float
    collar_id_mm: float
    collar_od_mm: float
    collar_length_mm: float
    flange_od_mm: float
    flange_thickness_mm: float
    bolt: str
    n_bolts: int
    pcd_mm: float
    register_spigot_od_mm: float
    register_spigot_length_mm: float
    clamp_style: str
    mass_kg: float
    friction_torque_capacity_nm: float
    torque_margin: float  # capacity / applied


@dataclass(frozen=True)
class RotorDiskAssembly:
    """One complete magnet+carrier disk (of two per motor)."""

    magnet: MagnetSectorMm
    carrier: RotorCarrierDiskMm
    retention: MagnetRetention
    magnets_mass_kg: float
    disk_mass_kg: float  # carrier + magnets + wrap


@dataclass(frozen=True)
class RotorFlangeDesign:
    role: str
    torque_nm: float
    rpm: float
    disk: RotorDiskAssembly
    n_disks: int
    hub: RotorHubMm
    mast_carrier: MastCarrierFlangeMm
    two_disk_rotor_mass_kg: float
    hub_mass_kg: float
    rotating_mass_kg: float  # 2 disks + hub (prop not included)
    mast_carrier_mass_kg: float
    notes: tuple[str, ...]


def _sector_volume_mm3(
    od: float, id_: float, arc_deg: float, thickness: float
) -> float:
    """Planform sector annulus × thickness."""
    frac = arc_deg / 360.0
    area = frac * pi * (od**2 - id_**2) / 4.0
    return area * thickness


def design_magnet_sector(layout: AfpmPhysicalLayout) -> MagnetSectorMm:
    r = layout.radial
    rot = layout.rotor
    od, id_ = r.magnet_od, r.magnet_id
    t = rot.magnet_thickness_mm
    arc = rot.magnet_arc_deg
    # Chord of circular arc at OD/ID
    chord_od = 2.0 * (od / 2.0) * sin(radians(arc / 2.0))
    chord_id = 2.0 * (id_ / 2.0) * sin(radians(arc / 2.0))
    vol = _sector_volume_mm3(od, id_, arc, t)
    return MagnetSectorMm(
        grade=rot.magnet_grade or MAGNET_GRADE,
        n_per_disk=rot.magnets_per_disk,
        thickness_mm=t,
        od_mm=od,
        id_mm=id_,
        arc_deg=arc,
        chord_od_mm=round(chord_od, 2),
        chord_id_mm=round(chord_id, 2),
        radial_length_mm=round(od / 2.0 - id_ / 2.0, 2),
        volume_mm3=round(vol, 1),
        mass_kg=round(vol * _RHO_NDFEB, 5),
    )


def design_carrier_disk(
    layout: AfpmPhysicalLayout, magnet: MagnetSectorMm
) -> RotorCarrierDiskMm:
    r = layout.radial
    rot = layout.rotor
    # Full yoke thickness under (and slightly inboard of) the magnets;
    # thin web from there down to the hub OD land
    od = r.od_active
    id_ = r.id_active - 4.0
    t = rot.carrier_thickness_mm
    web_t = 1.5
    hub_od = layout.mechanical.bearing_bore_mm - 0.25
    web_id = round(hub_od + 0.05, 2)
    # Face-bond (pocket_depth=0); optional 0.3 mm recess later
    pocket = 0.0
    hub_land_od = magnet.id_mm - 0.5
    hub_land_id = web_id
    vol = pi / 4.0 * (
        (od**2 - id_**2) * t + max(id_**2 - web_id**2, 0.0) * web_t
    )
    material = rot.carrier_material or ROTOR_CARRIER
    rho = _RHO_STEEL if "steel" in material.lower() else _RHO_AL7075
    return RotorCarrierDiskMm(
        material=material,
        od_mm=od,
        id_mm=round(id_, 1),
        thickness_mm=t,
        web_id_mm=web_id,
        web_thickness_mm=web_t,
        magnet_pocket_depth_mm=pocket,
        hub_land_od_mm=round(hub_land_od, 1),
        hub_land_id_mm=round(hub_land_id, 1),
        volume_mm3=round(vol, 1),
        mass_kg=round(vol * rho, 5),
    )


def design_retention(
    layout: AfpmPhysicalLayout, magnet: MagnetSectorMm
) -> MagnetRetention:
    rpm = layout.geometry.rpm
    omega = rpm * 2.0 * pi / 60.0
    r_tip = magnet.od_mm / 2000.0  # m
    v_tip = omega * r_tip
    # Bond shear order-of-magnitude: ρ r ω² × thickness (MPa if SI)
    # σ ~ ρ_magnet * r * ω² * hm  (tensile hoop demand on wrap / bond)
    sigma_pa = (_RHO_NDFEB * 1e9) * r_tip * omega**2 * (magnet.thickness_mm / 1000.0)
    sigma_mpa = sigma_pa / 1e6
    wrap_t = 0.25  # mm CFRP hoop over magnet OD
    wrap_w = magnet.thickness_mm + 1.0
    wrap_vol = pi * magnet.od_mm * wrap_t * wrap_w
    wrap_m = wrap_vol * _RHO_WRAP
    # At motor OD tip ~12 m/s, stress is tiny; retain for FOD / demag handling
    ok = sigma_mpa < 5.0 and v_tip < 40.0
    return MagnetRetention(
        method=layout.rotor.retention or MAGNET_RETENTION,
        wrap_thickness_mm=wrap_t,
        wrap_width_mm=round(wrap_w, 2),
        wrap_mass_kg_per_disk=round(wrap_m, 5),
        adhesive="structural_epoxy_high_temp_180C",
        tip_speed_mps=round(v_tip, 2),
        tip_centrifugal_stress_mpa=round(sigma_mpa, 3),
        retention_ok=ok,
    )


def design_rotor_hub(layout: AfpmPhysicalLayout) -> RotorHubMm:
    m = layout.mechanical
    a = layout.axial
    # Sleeve rides inside the bearing bores; carriers land on its OD
    bore = m.through_bore_mm
    od = round(m.bearing_bore_mm - 0.25, 2)
    # Axial: both rotor disks + gaps + stator + small shoulders
    length = a.active_stack + 4.0
    seat_od = m.bearing_bore_mm
    seat_w = a.bearing_stack / 2.0
    # Bolt circle must sit on the flange annulus outboard of the hub tube
    pcd = od + PROP_PCD_CLEARANCE_MM
    flange_od = pcd + PROP_FLANGE_RADIAL_MM
    flange_t = 5.0
    # Mass: tube + prop flange disk (annulus outside hub OD)
    tube_vol = pi / 4.0 * (od**2 - bore**2) * length
    flange_vol = pi / 4.0 * (flange_od**2 - od**2) * flange_t
    mass = (tube_vol + flange_vol) * _RHO_AL7075
    return RotorHubMm(
        material=HUB_MATERIAL,
        bore_mm=round(bore, 1),
        od_mm=round(od, 1),
        length_mm=round(length, 1),
        bearing_seat_od_mm=round(seat_od, 1),
        bearing_seat_width_mm=round(seat_w, 1),
        prop_flange_od_mm=round(flange_od, 1),
        prop_flange_thickness_mm=flange_t,
        prop_bolt=PROP_BOLT,
        prop_n_bolts=PROP_BOLTS,
        prop_pcd_mm=round(pcd, 1),
        mass_kg=round(mass, 4),
    )


def design_mast_carrier(
    layout: AfpmPhysicalLayout,
    *,
    mast_od_mm: float = 40.0,
) -> MastCarrierFlangeMm:
    """
    Split collar on mast + flange face for 6× M4 into motor endbell.

    Friction torque capacity (dry Al, μ≈0.2, 75% proof preload on M4):
      T = n * μ * F_preload * (PCD/2)
    """
    torque = layout.geometry.continuous_torque_nm
    collar_id = mast_od_mm + 0.05  # clamp fit
    collar_od = 52.0
    collar_len = 18.0
    flange_od = 85.0  # fits inside through-bore envelope / endbell face
    flange_t = 6.0
    pcd = MOUNT_PCD_MM
    # M4 8.8 proof ~2200 N; use 0.7× for install preload
    f_preload = 0.7 * 2200.0
    mu = 0.20
    t_cap = N_MOUNT_BOLTS * mu * f_preload * (pcd / 2000.0)  # N·m
    margin = t_cap / torque if torque > 0 else 99.0

    # Mass: collar cylinder + flange annulus − bolt holes (ignore holes)
    collar_vol = pi / 4.0 * (collar_od**2 - collar_id**2) * collar_len
    flange_vol = pi / 4.0 * (flange_od**2 - collar_od**2) * flange_t
    mass = (collar_vol + flange_vol) * _RHO_AL7075

    return MastCarrierFlangeMm(
        material=HUB_MATERIAL,
        mast_od_mm=mast_od_mm,
        collar_id_mm=round(collar_id, 2),
        collar_od_mm=collar_od,
        collar_length_mm=collar_len,
        flange_od_mm=flange_od,
        flange_thickness_mm=flange_t,
        bolt=MOUNT_BOLT,
        n_bolts=N_MOUNT_BOLTS,
        pcd_mm=pcd,
        register_spigot_od_mm=round(layout.mechanical.bearing_od_mm - 0.2, 1),
        register_spigot_length_mm=3.0,
        clamp_style="split_collar_2pc_with_pinch_bolts",
        mass_kg=round(mass, 4),
        friction_torque_capacity_nm=round(t_cap, 1),
        torque_margin=round(margin, 2),
    )


def design_rotor_disk(layout: AfpmPhysicalLayout) -> RotorDiskAssembly:
    mag = design_magnet_sector(layout)
    carrier = design_carrier_disk(layout, mag)
    ret = design_retention(layout, mag)
    mags_m = mag.mass_kg * mag.n_per_disk
    disk_m = carrier.mass_kg + mags_m + ret.wrap_mass_kg_per_disk
    return RotorDiskAssembly(
        magnet=mag,
        carrier=carrier,
        retention=ret,
        magnets_mass_kg=round(mags_m, 4),
        disk_mass_kg=round(disk_m, 4),
    )


def design_rotor_flange(
    layout: AfpmPhysicalLayout,
    *,
    mast_od_mm: float = 40.0,
) -> RotorFlangeDesign:
    disk = design_rotor_disk(layout)
    hub = design_rotor_hub(layout)
    carrier = design_mast_carrier(layout, mast_od_mm=mast_od_mm)
    n_disks = layout.rotor.n_disks
    two = disk.disk_mass_kg * n_disks
    rotating = two + hub.mass_kg
    notes = [
        f"{n_disks}× rotor disks, {disk.magnet.n_per_disk}× {disk.magnet.grade} "
        f"sectors/disk, arc {disk.magnet.arc_deg:.1f}°",
        f"Retention: {disk.retention.method}; tip {disk.retention.tip_speed_mps:.1f} m/s "
        f"(σ≈{disk.retention.tip_centrifugal_stress_mpa:.2f} MPa)",
        f"Hub prop flange {hub.prop_n_bolts}× {hub.prop_bolt} on PCD "
        f"{hub.prop_pcd_mm:.0f} mm",
        f"Mast carrier {carrier.n_bolts}× {carrier.bolt} on PCD "
        f"{carrier.pcd_mm:.0f} mm; friction T_cap={carrier.friction_torque_capacity_nm:.0f} N·m "
        f"(margin {carrier.torque_margin:.1f}× vs {layout.geometry.continuous_torque_nm:.0f} N·m)",
        "Stator housing endbell bolts to mast carrier; rotors drive prop via hub sleeve",
    ]
    if carrier.torque_margin < 1.5:
        notes.append("WARNING: mount friction margin < 1.5 — add pins or raise preload")
    if not disk.retention.retention_ok:
        notes.append("WARNING: check magnet retention at peak rpm")

    return RotorFlangeDesign(
        role=layout.role,
        torque_nm=layout.geometry.continuous_torque_nm,
        rpm=layout.geometry.rpm,
        disk=disk,
        n_disks=n_disks,
        hub=hub,
        mast_carrier=carrier,
        two_disk_rotor_mass_kg=round(two, 4),
        hub_mass_kg=hub.mass_kg,
        rotating_mass_kg=round(rotating, 4),
        mast_carrier_mass_kg=carrier.mass_kg,
        notes=tuple(notes),
    )


def design_twin_rotor_flanges(
    upper_layout: AfpmPhysicalLayout,
    lower_layout: AfpmPhysicalLayout,
    *,
    mast_od_mm: float = 40.0,
) -> tuple[RotorFlangeDesign, RotorFlangeDesign]:
    return (
        design_rotor_flange(upper_layout, mast_od_mm=mast_od_mm),
        design_rotor_flange(lower_layout, mast_od_mm=mast_od_mm),
    )


def ascii_rotor_sketch(design: RotorFlangeDesign) -> str:
    d = design.disk
    h = design.hub
    m = design.mast_carrier
    return "\n".join(
        [
            f"Rotor + flange sketch — {design.role} (axial, mm)",
            "",
            "  prop flange          magnet disk A      stator      magnet disk B",
            f"  ({h.prop_n_bolts}×{h.prop_bolt} PCD{h.prop_pcd_mm:.0f})",
            "     ║════════════════╗     gap      ║      gap     ╔════════════════",
            f"     ║  hub sleeve   ║  NdFeB×{d.magnet.n_per_disk:<2} ║ SMC   ║ "
            f"NdFeB×{d.magnet.n_per_disk:<2} ║",
            f"     ║  Ø{h.od_mm:.0f}/{h.bore_mm:.0f}         ║  +Fe yoke    ║       ║ "
            f"+Fe yoke    ║",
            "     ║════════════════╝              ║              ╚════════════════",
            "              │←—— thin-section bearings ——→│",
            f"              mast Ø{m.mast_od_mm:.0f}  ·  carrier flange "
            f"{m.n_bolts}×{m.bolt} PCD{m.pcd_mm:.0f}",
            f"              (collar Ø{m.collar_od_mm:.0f}×{m.collar_length_mm:.0f}, "
            f"flange Ø{m.flange_od_mm:.0f}×{m.flange_thickness_mm:.0f})",
        ]
    )


def format_rotor_flange_report(
    upper: RotorFlangeDesign,
    lower: RotorFlangeDesign,
) -> str:
    du, dl = upper.disk, lower.disk
    lines = [
        "=== Rotor magnet disk + mast carrier / flange ===",
        f"Common iron/magnet: {dl.magnet.n_per_disk} poles × 2 disks, "
        f"{dl.magnet.grade} on {dl.carrier.material}",
        f"Retention: {dl.retention.method}",
        "",
        ascii_rotor_sketch(lower),
        "",
        "--- Magnet sector (identical U/L) ---",
        f"  Envelope:      Ø{dl.magnet.od_mm:.1f} / {dl.magnet.id_mm:.1f} × "
        f"{dl.magnet.thickness_mm:.2f} mm",
        f"  Arc / chords:  {dl.magnet.arc_deg:.2f}°  "
        f"(OD chord {dl.magnet.chord_od_mm:.2f}, ID {dl.magnet.chord_id_mm:.2f} mm)",
        f"  Radial length: {dl.magnet.radial_length_mm:.2f} mm",
        f"  Mass/magnet:   {dl.magnet.mass_kg*1e3:.2f} g  "
        f"({dl.magnet.n_per_disk}/disk → {dl.magnets_mass_kg*1e3:.0f} g)",
        "",
        "--- Carrier disk (steel yoke) ---",
        f"  Plate:         Ø{dl.carrier.od_mm:.1f} / {dl.carrier.id_mm:.1f} × "
        f"{dl.carrier.thickness_mm:.2f} mm",
        f"  Inner web:     Ø{dl.carrier.id_mm:.1f} / {dl.carrier.web_id_mm:.1f} × "
        f"{dl.carrier.web_thickness_mm:.2f} mm (to hub)",
        f"  Hub land:      Ø{dl.carrier.hub_land_od_mm:.1f} / "
        f"{dl.carrier.hub_land_id_mm:.1f} mm",
        f"  Pocket:        face-bond (depth {dl.carrier.magnet_pocket_depth_mm:.1f} mm)",
        f"  Mass/carrier:  {dl.carrier.mass_kg*1e3:.1f} g",
        "",
        "--- Retention ---",
        f"  Wrap:          {dl.retention.wrap_thickness_mm:.2f} mm CFRP × "
        f"{dl.retention.wrap_width_mm:.1f} mm wide "
        f"({dl.retention.wrap_mass_kg_per_disk*1e3:.1f} g/disk)",
        f"  Adhesive:      {dl.retention.adhesive}",
        f"  Tip speed:     {dl.retention.tip_speed_mps:.1f} m/s  "
        f"σ≈{dl.retention.tip_centrifugal_stress_mpa:.2f} MPa "
        f"[{'OK' if dl.retention.retention_ok else 'CHECK'}]",
        "",
        "--- Rotating hub sleeve + prop flange ---",
        f"{'Item':<32} {'Upper':>10} {'Lower':>10}",
        "-" * 54,
        f"{'Hub OD / bore (mm)':<32} "
        f"{upper.hub.od_mm:>4.0f}/{upper.hub.bore_mm:<5.0f} "
        f"{lower.hub.od_mm:>4.0f}/{lower.hub.bore_mm:<5.0f}",
        f"{'Hub length (mm)':<32} {upper.hub.length_mm:>10.1f} "
        f"{lower.hub.length_mm:>10.1f}",
        f"{'Bearing seat Ø (mm)':<32} {upper.hub.bearing_seat_od_mm:>10.1f} "
        f"{lower.hub.bearing_seat_od_mm:>10.1f}",
        f"{'Prop flange Ø×t (mm)':<32} "
        f"{upper.hub.prop_flange_od_mm:.0f}×{upper.hub.prop_flange_thickness_mm:.0f} mm"
        f"   "
        f"{lower.hub.prop_flange_od_mm:.0f}×{lower.hub.prop_flange_thickness_mm:.0f} mm",
        f"{'Prop bolts':<32} "
        f"{upper.hub.prop_n_bolts}×{upper.hub.prop_bolt}@{upper.hub.prop_pcd_mm:.0f}"
        f"      "
        f"{lower.hub.prop_n_bolts}×{lower.hub.prop_bolt}@{lower.hub.prop_pcd_mm:.0f}",
        f"{'Hub mass (g)':<32} {upper.hub_mass_kg*1e3:>10.1f} "
        f"{lower.hub_mass_kg*1e3:>10.1f}",
        "",
        "--- Mast carrier (stator reaction) ---",
        f"{'Item':<32} {'Upper':>10} {'Lower':>10}",
        "-" * 54,
        f"{'Mast / collar ID (mm)':<32} "
        f"{upper.mast_carrier.mast_od_mm:.0f}/{upper.mast_carrier.collar_id_mm:.2f}"
        f"     "
        f"{lower.mast_carrier.mast_od_mm:.0f}/{lower.mast_carrier.collar_id_mm:.2f}",
        f"{'Collar Ø×L (mm)':<32} "
        f"{upper.mast_carrier.collar_od_mm:.0f}×{upper.mast_carrier.collar_length_mm:.0f}"
        f"        "
        f"{lower.mast_carrier.collar_od_mm:.0f}×{lower.mast_carrier.collar_length_mm:.0f}",
        f"{'Flange Ø×t (mm)':<32} "
        f"{upper.mast_carrier.flange_od_mm:.0f}×{upper.mast_carrier.flange_thickness_mm:.0f}"
        f"        "
        f"{lower.mast_carrier.flange_od_mm:.0f}×{lower.mast_carrier.flange_thickness_mm:.0f}",
        f"{'Mount bolts':<32} "
        f"{upper.mast_carrier.n_bolts}×{upper.mast_carrier.bolt}"
        f"@{upper.mast_carrier.pcd_mm:.0f}"
        f"      "
        f"{lower.mast_carrier.n_bolts}×{lower.mast_carrier.bolt}"
        f"@{lower.mast_carrier.pcd_mm:.0f}",
        f"{'Register spigot Ø (mm)':<32} "
        f"{upper.mast_carrier.register_spigot_od_mm:>10.1f} "
        f"{lower.mast_carrier.register_spigot_od_mm:>10.1f}",
        f"{'Friction T_cap (N·m)':<32} "
        f"{upper.mast_carrier.friction_torque_capacity_nm:>10.1f} "
        f"{lower.mast_carrier.friction_torque_capacity_nm:>10.1f}",
        f"{'Torque margin':<32} {upper.mast_carrier.torque_margin:>9.1f}× "
        f"{lower.mast_carrier.torque_margin:>9.1f}×",
        f"{'Carrier mass (g)':<32} {upper.mast_carrier_mass_kg*1e3:>10.1f} "
        f"{lower.mast_carrier_mass_kg*1e3:>10.1f}",
        "",
        "--- Mass summary ---",
        f"{'Item':<32} {'Upper':>10} {'Lower':>10}",
        "-" * 54,
        f"{'One disk (g)':<32} {du.disk_mass_kg*1e3:>10.1f} "
        f"{dl.disk_mass_kg*1e3:>10.1f}",
        f"{'Two disks (g)':<32} {upper.two_disk_rotor_mass_kg*1e3:>10.1f} "
        f"{lower.two_disk_rotor_mass_kg*1e3:>10.1f}",
        f"{'Rotating (2 disk+hub) (g)':<32} {upper.rotating_mass_kg*1e3:>10.1f} "
        f"{lower.rotating_mass_kg*1e3:>10.1f}",
        f"{'Mast carrier (g)':<32} {upper.mast_carrier_mass_kg*1e3:>10.1f} "
        f"{lower.mast_carrier_mass_kg*1e3:>10.1f}",
        "",
        "Notes (lower):",
    ]
    for n in lower.notes:
        lines.append(f"  • {n}")
    if abs(upper.torque_nm - lower.torque_nm) > 0.5:
        lines.append(
            f"  • Upper T={upper.torque_nm:.1f} N·m → mount margin "
            f"{upper.mast_carrier.torque_margin:.1f}×"
        )
    lines.extend(
        [
            "",
            "Build sequence (one motor) — standard shop processes only:",
            "  1. Waterjet 4130 yoke blanks; lathe-face inner web + bore",
            "  2. Face-bond 30 magnet sectors per disk (epoxy); cure; "
            "wet-layup CFRP hoop at OD; balance",
            "  3. Turn Al7075 hub sleeve; bolt/Loctite yoke webs onto hub "
            "shoulders; set bearing seats",
            "  4. Fit catalog deep-groove bearings (2RS sealed) into endbell "
            "pockets with wave-spring preload",
            "  5. Clamp mast carrier to Ø40 mast; register spigot into endbell",
            "  6. Torque 6× M4 flange bolts; verify airgaps both sides",
            "  7. Bolt prop hub to rotating flange (6× M5)",
        ]
    )
    return "\n".join(lines)
