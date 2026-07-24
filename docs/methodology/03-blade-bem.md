# Blade design (BEM)

**Module:** `bem.py`, `blade_design.py`  
**Report:** `ard-size --blades`

## Purpose

Design a common planform for upper and lower rotors, find the yaw-trimmed hover state, and validate the mission FM / power budget. Also replace areal blade mass guesses with a structural build-up.

## Aerodynamic model

Single-rotor BEM with:

- Linear lift curve, quadratic drag polar \(C_d = C_{d0} + k C_l^2\)
- Prandtl tip loss in the momentum residual (not double-counted on blade-element thrust)
- Climb-form momentum when external axial inflow is present

Lower rotor sees upper wake as \(1.5\,v_i\) over a contracted radius \(0.78\,R\).

## Planform & pitch

- Solidity from target \(C_T/\sigma\) (~0.10–0.12)
- Linear taper (~2.2:1), hyperbolic washout 12°
- **Fixed** tip pitch differs upper vs lower; yaw control is RPM differential

Frozen: chord 90.9 → 41.3 mm, tip pitch 8.5° / 9.0°, \(C_T/\sigma \approx 0.12\).

## Trim iteration

1. Pitch upper for its thrust share (isolated)  
2. Set lower pitch for **torque = upper torque** in the wake  
3. Update thrust split from achieved thrusts; repeat  

Converges to ~57% thrust on upper, equal torques.

## Structural mass

Spar caps sized from 2g design root bending; CFRP skins + foam core by planform area; root fittings. Aircraft total ~1.94 kg vs structure budget 2.24 kg. Structure model areal density set to 0.30 kg/m² of disk to keep margin over the build-up.

## Build process

Wet layup in a two-part mold — treated as standard shop process, consistent with the motor BOM ceiling.
