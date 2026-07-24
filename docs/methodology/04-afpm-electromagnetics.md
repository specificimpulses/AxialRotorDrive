# AFPM electromagnetic sizing

**Module:** `afpm_geometry.py`, `afpm_detail.py`, `afpm.py`  
**Reports:** `ard-size`, `ard-size --afpm-detail`, `ard-size --lambda-trade`

## Topology

Dual-rotor, yokeless segmented armature (YASA-like): one stator, two magnet disks, NS flux through the stator. Conductors face both gaps; electric loading must not be double-counted as if there were two independent stator current sheets.

## Torque sizing

Continuous torque sets outer diameter at prescribed loadings \((B_{\mathrm{avg}}, A, k_w, \lambda)\). Diameter ratio \(\lambda = D_{\mathrm{in}}/D_{\mathrm{out}}\) is frozen at **0.74** for pitch-web packaging (see methodology 06).

Air short-duty ADVANCED loadings (freeze):

| Quantity | Value |
|----------|--------|
| \(B_{\mathrm{avg}}\) | 0.78 T |
| Electric loading \(A\) | 34 kA/m |
| Current density \(J\) | 10.5 A/mm² |
| Airgap | 1.4 mm |
| Magnet | N42SH class remanence in model |

## Mass model (reconciled)

- **Copper** from phase ampere-turns implied by dq torque, mean turn length, and \(J\)
- **SMC** tooth mass with tooth/slot fractions (not solid annulus)
- **Steel yokes** on both rotors — thickness from pole flux / allowable yoke \(B\)
- Housing fraction (~×1.26 on active) for fins / endbells / potting

Part-level stator coil + rotor flange build-up must agree with analytic active mass within test tolerances (~15%).

## Thermal

Short-duty air: winding temperature rise from copper loss energy over the mission, rejected through prop-wash convection on finned housing area. Limit 110 K. Frozen point ~31 K — comfortable, but wash assumption must be confirmed in hover.

## Electrical

200 V DC bus, SVPWM utilization, turns chosen so back-EMF fits the bus at rated RPM. Parallel paths = 2 in the physical layout (coil build).
