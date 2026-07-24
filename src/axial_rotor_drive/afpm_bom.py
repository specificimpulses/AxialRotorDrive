"""Manufacturing BOM for one AFPM motor — buildability check.

Every line is classified by process. The design intent is that nothing
requires exotic tooling: no compaction dies, no castings, no filament
winding machine, no EDM, no custom laminations, no vacuum impregnation.
Processes are limited to: 3-axis CNC mill, lathe, waterjet (or laser),
hand/lathe coil winding, epoxy bonding, wet layup, and catalog purchases.
"""

from __future__ import annotations

from dataclasses import dataclass

from .afpm_layout import AfpmPhysicalLayout
from .afpm_rotor_flange import RotorFlangeDesign
from .afpm_stator_coil import StatorCoilDesign


@dataclass(frozen=True)
class BomLine:
    item: str
    qty: int
    material: str
    process: str
    source: str  # COTS | machined | made-to-order | consumable
    note: str = ""


def build_bom(
    layout: AfpmPhysicalLayout,
    coil: StatorCoilDesign,
    rotor: RotorFlangeDesign,
) -> list[BomLine]:
    seg = coil.segment
    wire = coil.coil.wire
    mag = rotor.disk.magnet
    car = rotor.disk.carrier
    hub = rotor.hub
    mech = layout.mechanical
    r = layout.radial

    wire_desc = f"AWG {wire.awg}" + (
        f" ×{wire.strands} in hand" if wire.strands > 1 else ""
    )

    return [
        BomLine(
            "SMC stator segment",
            coil.n_segments,
            "Somaloy 700HR 5P (prototyping block)",
            "CNC mill, carbide, 3-axis",
            "machined",
            f"{seg.radial_length_mm:.1f}×{seg.tooth_width_mean_mm:.1f}"
            f"×{seg.axial_mm:.1f} mm; blocks are stock supplier items",
        ),
        BomLine(
            "Coil bobbin",
            coil.n_segments,
            "PA12 (SLS) or machined PET",
            "SLS print service / lathe",
            "made-to-order",
            f"wall {coil.bobbin.wall_mm:.2f} mm",
        ),
        BomLine(
            "Concentrated coil",
            coil.n_segments,
            f"magnet wire, {wire_desc}, heavy build",
            "hand / lathe winding",
            "machined",
            f"{coil.coil.turns} turns, single axial column, "
            f"{coil.coil.copper_fill_factor:.0%} bare fill",
        ),
        BomLine(
            "Phase bus ring",
            3,
            "C110 copper sheet",
            "waterjet + solder",
            "machined",
            "or 2 oz copper PCB ring",
        ),
        BomLine(
            "Stator band (segment ring)",
            1,
            "Al6061 tube",
            "lathe + mill pockets",
            "machined",
            f"Ø{r.od_active:.0f} land; 36 locating pockets",
        ),
        BomLine(
            "Housing band + fins",
            1,
            "Al6061",
            "lathe + mill (or bonded fin ring)",
            "machined",
            f"Ø{r.od_housing:.0f} mm",
        ),
        BomLine(
            "Endbell",
            2,
            "Al6061 plate",
            "lathe",
            "machined",
            "bearing pocket + spigot register",
        ),
        BomLine(
            "Magnet sector",
            mag.n_per_disk * rotor.n_disks,
            f"NdFeB {mag.grade}",
            "supplier wire-cut + ground",
            "made-to-order",
            f"{mag.radial_length_mm:.1f} mm radial × {mag.thickness_mm:.1f} mm, "
            f"{mag.arc_deg:.1f}° arc; standard supplier order, no tooling",
        ),
        BomLine(
            "Rotor yoke carrier",
            rotor.n_disks,
            car.material,
            "waterjet blank + lathe web/bore",
            "machined",
            f"Ø{car.od_mm:.0f}, yoke {car.thickness_mm:.1f} mm, "
            f"web {car.web_thickness_mm:.1f} mm to Ø{car.web_id_mm:.0f}",
        ),
        BomLine(
            "Magnet hoop wrap",
            rotor.n_disks,
            "carbon tow + epoxy",
            "wet layup (hand)",
            "consumable",
            f"{rotor.disk.retention.wrap_thickness_mm:.2f} mm at magnet OD",
        ),
        BomLine(
            "Hub sleeve + prop flange",
            1,
            hub.material,
            "lathe + mill bolt patterns",
            "machined",
            f"Ø{hub.od_mm:.1f}/{hub.bore_mm:.1f} × {hub.length_mm:.0f} mm",
        ),
        BomLine(
            "Bearing",
            2,
            "52100 steel, sealed",
            "catalog purchase",
            "COTS",
            mech.bearing_type,
        ),
        BomLine(
            "Wave spring (preload)",
            2,
            "17-7PH",
            "catalog purchase",
            "COTS",
            f"for Ø{mech.bearing_od_mm:.0f} pocket",
        ),
        BomLine(
            "Mast carrier flange",
            1,
            rotor.mast_carrier.material,
            "lathe + mill",
            "machined",
            f"split collar Ø{rotor.mast_carrier.collar_od_mm:.0f}, "
            f"{rotor.mast_carrier.n_bolts}×{rotor.mast_carrier.bolt}",
        ),
        BomLine(
            "Fasteners",
            24,
            "A2/8.8 M4–M5",
            "catalog purchase",
            "COTS",
            "flange, yoke, prop bolts",
        ),
        BomLine(
            "Potting / adhesive",
            1,
            "filled epoxy, 180 °C structural",
            "hand application",
            "consumable",
            "room-temperature cure acceptable (short duty)",
        ),
        BomLine(
            "ESC (200 V class)",
            1,
            "—",
            "catalog purchase",
            "COTS",
            f"≥{layout.electrical.phase_current_rms_a*1.5:.0f} A rms phase, "
            "HV UAV ESC",
        ),
    ]


def format_bom_report(
    layout: AfpmPhysicalLayout,
    coil: StatorCoilDesign,
    rotor: RotorFlangeDesign,
) -> str:
    bom = build_bom(layout, coil, rotor)
    lines = [
        f"=== Manufacturing BOM — one {layout.role} motor ===",
        "Process ceiling: 3-axis CNC, lathe, waterjet, hand winding, epoxy,",
        "wet layup, catalog purchases. No dies, castings, EDM, filament",
        "winding, custom laminations, or vacuum impregnation required.",
        "",
        f"{'Item':<26} {'Qty':>4}  {'Material':<36} {'Process':<34} {'Source':<13}",
        "-" * 118,
    ]
    for b in bom:
        lines.append(
            f"{b.item:<26} {b.qty:>4}  {b.material:<36} {b.process:<34} "
            f"{b.source:<13}"
        )
        if b.note:
            lines.append(f"{'':<32}{b.note}")
    n_cots = sum(1 for b in bom if b.source == "COTS")
    n_mach = sum(1 for b in bom if b.source == "machined")
    n_mto = sum(1 for b in bom if b.source == "made-to-order")
    lines.extend(
        [
            "",
            f"Line items: {len(bom)}  (COTS {n_cots}, machined in-house/job-shop "
            f"{n_mach}, made-to-order {n_mto})",
            "Made-to-order items (magnets, SLS bobbins) are standard supplier",
            "orders from drawings — no customer-owned tooling.",
        ]
    )
    return "\n".join(lines)
