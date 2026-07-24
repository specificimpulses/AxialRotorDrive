# AxialRotorDrive

Analytical sizing, detailed design, and CAD export for a coaxial heavy-lift drone driven by twin direct-drive axial-flux permanent-magnet (AFPM) motors.

Built against the DARPA Lift Challenge 2:1 payload-to-aircraft target. The frozen configuration is an honest engineering close at **~1.88**, short of 2:1 by about **1.6 kg** under the 55 lb aircraft cap — see the [executive debrief](docs/executive-debrief.md).

## Frozen configuration (quick look)

| Item | Value |
|------|--------|
| Mission | 110 lb payload, ≤55 lb aircraft, 4+1 nmi @ 250 ft, ≤30 min |
| Achieved ratio | **1.88** (aircraft ~58.4 lb required) |
| Coax rotors | Ø2.18 m, 1401 rpm, tip M=0.47, FM booked 0.735 |
| Hover | 9.59 kW shaft, **32.7 N·m each** (equal-torque yaw trim) |
| Motors | Identical twins, dual-rotor YASA-like, air short-duty |
| Motor envelope | **Ø153.9 / 113.9 mm, λ=0.74**, 3.65 kg each |
| Pitch path | Rotating-frame AF linear actuator on carrier web (not sized yet) |

## Documentation

| Document | Audience |
|----------|----------|
| [Executive debrief](docs/executive-debrief.md) | Project manager — status, freezes, risks, next decisions |
| [Current configuration report](docs/reports/current-configuration.md) | Engineering freeze sheet |
| [Methodologies](docs/methodology/) | How aero, motor, blades, mass, and CAD were built |
| [Open items](docs/reports/open-items.md) | Work remaining before build release |

## Install

```bash
python -m pip install -e ".[dev]"
# optional CAD export
python -m pip install -e ".[cad]"
```

## Common commands

```bash
ard-size                    # full mission + motor sizing report
ard-size --blades           # BEM blade pass / FM validation
ard-size --afpm-layout      # physical layout / CAD dimensions
ard-size --stator-coil      # stator / coil pack
ard-size --rotor-flange     # rotor disks, hub, mast carrier
ard-size --bom              # manufacturing BOM (standard shop only)
ard-size --lambda-trade     # Din/Dout trade at --torque-nm / --rpm
ard-size --export-step export/   # Onshape STEP pack (needs [cad])
ard-size --trade            # disk loading / tip speed sweep
pytest
```

## Repository layout

```
src/axial_rotor_drive/   Python package (sizing → detail → CAD)
tests/                   Regression and freeze checks
docs/                    Debrief, methodologies, reports
export/                  Generated STEP (gitignored)
```

## License / ownership

Internal project tooling. Treat design freezes in `docs/reports/` as the configuration authority; regenerate numerical reports from the CLI rather than hand-editing numbers in markdown.
