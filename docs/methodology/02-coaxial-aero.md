# Coaxial aerodynamics

**Module:** `coaxial.py`, `momentum.py`  
**Validated by:** `blade_design.py` (BEM)

## Purpose

Size hover shaft power and torque for a coaxial pair at a chosen radius and tip speed, including interference and figure of merit.

## Ideal power

For each rotor, ideal induced power is the classical disk result:

\[
P_{\mathrm{ideal},i} = T_i \sqrt{\frac{T_i}{2\rho A}}
\]

Separate-disk sum \(P_{\mathrm{ideal,sep}}\) is then multiplied by an empirical interference factor \(\kappa_{\mathrm{int}}\) (~1.28 for equal thrust split) and divided by figure of merit:

\[
P_{\mathrm{shaft}} = \frac{\kappa_{\mathrm{int}}\, P_{\mathrm{ideal,sep}}}{\mathrm{FM}}
\]

## Yaw trim (important)

A coax with no anti-torque device must have **zero net yaw** in trimmed hover. Therefore rotor **torques are equal** (and at matched RPM, shaft powers are equal). Thrust is *not* forced equal — the lower rotor works in the upper wake and carries less thrust at the same torque.

Early sizing split power by thrust×induced-velocity bookkeeping (26 / 40.6 N·m). That was incorrect for trim. Corrected model: **32.7 / 32.7 N·m** at the frozen point. Motors are identical.

## Booked vs achieved FM

Mission sizing books FM = 0.735. The BEM blade pass reports \(P_{\mathrm{BEM}} / P_{\mathrm{ideal,sep}}\) and compares to \(\kappa/\mathrm{FM}\). Frozen point: 1.733 vs 1.741 — pass with thin margin.

## Tip speed / Mach

Tip Mach at freeze: 0.47. Tip speed trades against disk loading in `trades.py`; surface is flat enough that we prefer M≈0.47 over chasing ~100 g of margin at higher tip speed.
