"""Unit helpers and ISA sea-level defaults."""

from __future__ import annotations

G0 = 9.80665  # m/s^2
RHO_SL = 1.225  # kg/m^3
LB_TO_KG = 0.45359237
KG_TO_LB = 1.0 / LB_TO_KG
LBF_TO_N = LB_TO_KG * G0


def lb_to_kg(mass_lb: float) -> float:
    return mass_lb * LB_TO_KG


def kg_to_lb(mass_kg: float) -> float:
    return mass_kg * KG_TO_LB


def lbf_to_n(force_lbf: float) -> float:
    return force_lbf * LBF_TO_N


def rpm_to_omega(rpm: float) -> float:
    return rpm * (2.0 * 3.141592653589793) / 60.0


def omega_to_rpm(omega: float) -> float:
    return omega * 60.0 / (2.0 * 3.141592653589793)
