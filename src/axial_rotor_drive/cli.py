"""CLI entry points for AxialRotorDrive sizing tools."""

from __future__ import annotations

import argparse

from .afpm import DEFAULT_DC_BUS_V, DEFAULT_SHARED_OD, AfpmTier
from .afpm_detail import (
    format_lambda_trade_table,
    format_twin_geometry_report,
    size_shared_od_pair,
    sweep_diameter_ratio,
)
from .afpm_geometry import (
    AfpmCooling,
    AfpmTopology,
    format_afpm_report,
    size_afpm_geometry,
)
from .afpm_layout import build_twin_layouts, format_layout_report
from .afpm_rotor_flange import design_twin_rotor_flanges, format_rotor_flange_report
from .afpm_stator_coil import design_twin_stator_coils, format_stator_coil_report
from .darpa_lift import AIRCRAFT_MAX_LB, PAYLOAD_QUALIFY_LB, DarpaLiftMission
from .sizing import REFINED_2TO1, format_mission_report, size_darpa_lift
from .trades import format_trade_table, sweep_2to1


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="ard-size",
        description="DARPA Lift Challenge coaxial + AFPM sizing",
    )
    p.add_argument("--payload-lb", type=float, default=PAYLOAD_QUALIFY_LB)
    p.add_argument(
        "--aircraft-lb",
        type=float,
        default=AIRCRAFT_MAX_LB,
        help="weigh-in mass incl. battery (must be < 55 lb)",
    )
    p.add_argument(
        "--design-time-min",
        type=float,
        default=REFINED_2TO1["design_time_min"],
        help="target mission time used for cruise speed (limit is 30 min)",
    )
    p.add_argument(
        "--disk-loading",
        type=float,
        default=REFINED_2TO1["disk_loading_nm2"],
        help="N/m² per rotor",
    )
    p.add_argument(
        "--tip-speed",
        type=float,
        default=REFINED_2TO1["tip_speed_mps"],
        help="m/s",
    )
    p.add_argument(
        "--fm",
        type=float,
        default=REFINED_2TO1["figure_of_merit"],
        help="figure of merit",
    )
    p.add_argument(
        "--afpm-tier",
        choices=[t.value for t in AfpmTier],
        default=AfpmTier.ADVANCED.value,
    )
    p.add_argument(
        "--afpm-cooling",
        choices=[c.value for c in AfpmCooling],
        default=AfpmCooling.AIR_SHORT_DUTY.value,
        help="default air_short_duty (no oil loop in mass budget)",
    )
    p.add_argument(
        "--afpm-topology",
        choices=[t.value for t in AfpmTopology],
        default=AfpmTopology.DUAL_ROTOR.value,
    )
    p.add_argument(
        "--no-afpm-geometry",
        action="store_true",
        help="use Nm/kg tier prior instead of analytic geometry mass",
    )
    p.add_argument(
        "--cruise-power-ratio",
        type=float,
        default=None,
        help="optional override; default uses Glauert cruise model",
    )
    p.add_argument(
        "--trade",
        action="store_true",
        help="sweep disk loading × tip speed × design time for 2:1",
    )
    p.add_argument(
        "--afpm-only",
        action="store_true",
        help="size AFPM geometry from --torque-nm and --rpm only",
    )
    p.add_argument(
        "--stator-coil",
        action="store_true",
        help="stator segment + coil winding design",
    )
    p.add_argument(
        "--rotor-flange",
        action="store_true",
        help="rotor magnet disk + mast carrier / flange design",
    )
    p.add_argument(
        "--bom",
        action="store_true",
        help="manufacturing BOM / buildability report (one motor)",
    )
    p.add_argument(
        "--export-step",
        metavar="PATH",
        default=None,
        help="Onshape STEP pack (dir or .step stem): stationary+rotating fused + full",
    )
    p.add_argument(
        "--afpm-layout",
        action="store_true",
        help="physical layout / CAD dimension table for shared-OD AFPM",
    )
    p.add_argument(
        "--blades",
        action="store_true",
        help="BEM coaxial blade design pass (planform, trim, FM check, mass)",
    )
    p.add_argument(
        "--afpm-detail",
        action="store_true",
        help="detailed twin AFPM geometry + electrical for 2:1 torques",
    )
    p.add_argument(
        "--independent-od",
        action="store_true",
        help="size upper/lower OD independently (default is shared OD)",
    )
    p.add_argument(
        "--lambda-trade",
        action="store_true",
        help="sweep Din/Dout for --torque-nm at --rpm",
    )
    p.add_argument(
        "--dc-bus",
        type=float,
        default=DEFAULT_DC_BUS_V,
        help="V DC for electrical (default 200)",
    )
    p.add_argument("--torque-nm", type=float, default=40.6, help="with --afpm-only")
    p.add_argument("--rpm", type=float, default=1523.0, help="with --afpm-only")
    return p


def main(argv: list[str] | None = None) -> None:
    args = build_parser().parse_args(argv)
    tier = AfpmTier(args.afpm_tier)
    cooling = AfpmCooling(args.afpm_cooling)
    topo = AfpmTopology(args.afpm_topology)
    shared_od = DEFAULT_SHARED_OD and not args.independent_od

    if args.lambda_trade:
        trades = sweep_diameter_ratio(
            args.torque_nm, args.rpm, tier=tier, cooling=cooling
        )
        print(format_lambda_trade_table(trades))
        return

    if args.blades:
        from .blade_design import design_coaxial_blades, format_blade_report

        mission = DarpaLiftMission(
            payload_lb=args.payload_lb,
            aircraft_lb=args.aircraft_lb,
            design_time_min=args.design_time_min,
        )
        res = size_darpa_lift(
            mission=mission,
            disk_loading_nm2=args.disk_loading,
            tip_speed_mps=args.tip_speed,
            figure_of_merit=args.fm,
            afpm_tier=tier,
            afpm_cooling=cooling,
            afpm_topology=topo,
            shared_od=shared_od,
            dc_bus_v=args.dc_bus,
        )
        c = res.coaxial
        bp = design_coaxial_blades(
            c.total_thrust_n,
            c.radius_m,
            c.rpm,
            kappa_int_budget=c.interference_factor,
            fm_budget=c.figure_of_merit,
        )
        print(
            format_blade_report(
                bp,
                sizing_torque_upper_nm=c.torque_upper_nm,
                sizing_torque_lower_nm=c.torque_lower_nm,
                structure_blades_budget_kg=res.structure.blades_kg,
            )
        )
        return

    if (
        args.stator_coil
        or args.rotor_flange
        or args.bom
        or args.export_step
        or args.afpm_layout
        or args.afpm_detail
    ):
        mission = DarpaLiftMission(
            payload_lb=args.payload_lb,
            aircraft_lb=args.aircraft_lb,
            design_time_min=args.design_time_min,
        )
        res = size_darpa_lift(
            mission=mission,
            disk_loading_nm2=args.disk_loading,
            tip_speed_mps=args.tip_speed,
            figure_of_merit=args.fm,
            afpm_tier=tier,
            afpm_cooling=cooling,
            afpm_topology=topo,
            shared_od=shared_od,
            dc_bus_v=args.dc_bus,
        )
        tu, tl = res.coaxial.torque_upper_nm, res.coaxial.torque_lower_nm
        rpm = res.coaxial.rpm
        if shared_od:
            upper, lower = size_shared_od_pair(
                tu, tl, rpm, tier=tier, cooling=cooling
            )
        else:
            upper = size_afpm_geometry(
                tu, rpm, tier=tier, cooling=cooling, topology=topo
            )
            lower = size_afpm_geometry(
                tl, rpm, tier=tier, cooling=cooling, topology=topo
            )
        if args.stator_coil:
            layouts = build_twin_layouts(upper, lower, dc_bus_v=args.dc_bus)
            coils = design_twin_stator_coils(*layouts)
            print(format_stator_coil_report(*coils))
            return
        if args.rotor_flange:
            layouts = build_twin_layouts(upper, lower, dc_bus_v=args.dc_bus)
            rotors = design_twin_rotor_flanges(*layouts)
            print(format_rotor_flange_report(*rotors))
            return
        if args.bom:
            from .afpm_bom import format_bom_report

            layouts = build_twin_layouts(upper, lower, dc_bus_v=args.dc_bus)
            coils = design_twin_stator_coils(*layouts)
            rotors = design_twin_rotor_flanges(*layouts)
            print(format_bom_report(layouts[1], coils[1], rotors[1]))
            return
        if args.export_step:
            from pathlib import Path

            from .afpm_cad_step import export_afpm_onshape_pack
            from .afpm_rotor_flange import design_rotor_flange

            layouts = build_twin_layouts(upper, lower, dc_bus_v=args.dc_bus)
            target = Path(args.export_step)
            # Always export lower (driver) Onshape pack; dir also gets upper
            if target.suffix.lower() in {".step", ".stp"}:
                paths = export_afpm_onshape_pack(
                    target, layouts[1], design_rotor_flange(layouts[1])
                )
            else:
                target.mkdir(parents=True, exist_ok=True)
                paths = export_afpm_onshape_pack(
                    target / "afpm_lower.step",
                    layouts[1],
                    design_rotor_flange(layouts[1]),
                )
                export_afpm_onshape_pack(
                    target / "afpm_upper.step",
                    layouts[0],
                    design_rotor_flange(layouts[0]),
                )
            print("Wrote Onshape STEP pack:")
            for key in ("stationary", "rotating", "full", "notes"):
                if key in paths:
                    print(f"  {key:12} {paths[key].resolve()}")
            print()
            print(paths["notes"].read_text())
            return
        if args.afpm_layout:
            layouts = build_twin_layouts(upper, lower, dc_bus_v=args.dc_bus)
            print(format_layout_report(*layouts))
            return
        print(
            format_twin_geometry_report(
                upper, lower, dc_bus_v=args.dc_bus, shared_od=shared_od
            )
        )
        print("\n=== Diameter-ratio trade (lower motor) ===")
        print(
            format_lambda_trade_table(
                sweep_diameter_ratio(tl, rpm, tier=tier, cooling=cooling)
            )
        )
        return

    if args.afpm_only:
        geom = size_afpm_geometry(
            args.torque_nm, args.rpm, tier=tier, cooling=cooling, topology=topo
        )
        print(format_afpm_report(geom))
        return

    if args.trade:
        points = sweep_2to1(
            afpm_tier=tier,
            afpm_cooling=cooling,
            figure_of_merit=args.fm,
        )
        print(format_trade_table(points))
        return

    mission = DarpaLiftMission(
        payload_lb=args.payload_lb,
        aircraft_lb=args.aircraft_lb,
        design_time_min=args.design_time_min,
        cruise_power_ratio=args.cruise_power_ratio,
    )
    res = size_darpa_lift(
        mission=mission,
        disk_loading_nm2=args.disk_loading,
        tip_speed_mps=args.tip_speed,
        figure_of_merit=args.fm,
        afpm_tier=tier,
        afpm_cooling=cooling,
        afpm_topology=topo,
        use_afpm_geometry=not args.no_afpm_geometry,
        shared_od=shared_od,
        dc_bus_v=args.dc_bus,
    )
    print(format_mission_report(res))


if __name__ == "__main__":
    main()
