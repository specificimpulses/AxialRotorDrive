"""Design-space trades for the DARPA Lift 2:1 point."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .afpm import AfpmTier
from .afpm_geometry import AfpmCooling
from .darpa_lift import DarpaLiftMission
from .sizing import (
    REFINED_2TO1,
    MissionSizingResult,
    format_mission_report,
    size_darpa_lift,
)
from .units import kg_to_lb


@dataclass(frozen=True)
class TradePoint:
    disk_loading_nm2: float
    tip_speed_mps: float
    design_time_min: float
    result: MissionSizingResult

    @property
    def margin_kg(self) -> float:
        return self.result.budget.structure_margin_kg

    @property
    def feasible(self) -> bool:
        return self.result.feasible


def sweep_2to1(
    *,
    disk_loadings: list[float] | None = None,
    tip_speeds: list[float] | None = None,
    design_times_min: list[float] | None = None,
    afpm_tier: AfpmTier = AfpmTier.ADVANCED,
    afpm_cooling: AfpmCooling = AfpmCooling.AIR_SHORT_DUTY,
    figure_of_merit: float = float(REFINED_2TO1["figure_of_merit"]),
) -> list[TradePoint]:
    disk_loadings = disk_loadings or list(np.arange(70.0, 151.0, 10.0))
    tip_speeds = tip_speeds or list(np.arange(120.0, 171.0, 10.0))
    design_times_min = design_times_min or [14.0, 16.0, 18.0, 20.0, 22.0, 24.0]

    points: list[TradePoint] = []
    for dl in disk_loadings:
        for vt in tip_speeds:
            for tdes in design_times_min:
                mission = DarpaLiftMission(design_time_min=tdes)
                res = size_darpa_lift(
                    mission=mission,
                    disk_loading_nm2=float(dl),
                    tip_speed_mps=float(vt),
                    figure_of_merit=figure_of_merit,
                    afpm_tier=afpm_tier,
                    afpm_cooling=afpm_cooling,
                )
                points.append(
                    TradePoint(
                        disk_loading_nm2=float(dl),
                        tip_speed_mps=float(vt),
                        design_time_min=float(tdes),
                        result=res,
                    )
                )
    return points


def best_trade(points: list[TradePoint]) -> TradePoint:
    feasible = [p for p in points if p.feasible]
    pool = feasible if feasible else points
    return max(pool, key=lambda p: p.margin_kg)


def format_trade_table(points: list[TradePoint], *, top_n: int = 12) -> str:
    ranked = sorted(points, key=lambda p: p.margin_kg, reverse=True)
    lines = [
        f"{'DL':>6} {'Vtip':>6} {'Tdes':>5} {'Diam':>6} {'RPM':>5} "
        f"{'Battlb':>7} {'Proplb':>7} {'Strlb':>6} {'Marglb':>7} {'E_Wh':>6} OK",
        "-" * 78,
    ]
    for p in ranked[:top_n]:
        r = p.result
        lines.append(
            f"{p.disk_loading_nm2:6.0f} {p.tip_speed_mps:6.0f} {p.design_time_min:5.0f} "
            f"{2*r.coaxial.radius_m:6.2f} {r.coaxial.rpm:5.0f} "
            f"{kg_to_lb(r.budget.battery_kg):7.1f} "
            f"{kg_to_lb(r.budget.propulsion_kg):7.1f} "
            f"{kg_to_lb(r.budget.structure_required_kg):6.1f} "
            f"{kg_to_lb(r.budget.structure_margin_kg):7.1f} "
            f"{r.energy.elec_energy_wh:6.0f} "
            f"{'Y' if p.feasible else 'n'}"
        )
    best = best_trade(points)
    lines.extend(
        [
            "",
            "Best feasible (max structure margin):",
            f"  DL={best.disk_loading_nm2:.0f} N/m², "
            f"Vtip={best.tip_speed_mps:.0f} m/s, "
            f"Tdes={best.design_time_min:.0f} min, "
            f"margin={kg_to_lb(best.margin_kg):.1f} lb",
            "",
            format_mission_report(best.result),
        ]
    )
    return "\n".join(lines)
