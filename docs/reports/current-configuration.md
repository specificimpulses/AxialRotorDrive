# Current configuration freeze

**Status:** Engineering freeze for vehicle + AFPM + blades  
**Pitch actuator:** Envelope frozen; electromagnetic stack **not** frozen  
**Reproduce:** `ard-size`, `ard-size --blades`, `ard-size --afpm-layout`  
**Code anchors:** `REFINED_2TO1` in `sizing.py`; `AfpmLoading.diameter_ratio = 0.74`

---

## 1. Mission & vehicle

| Item | Freeze |
|------|--------|
| Payload | 110 lb (49.90 kg) |
| Aircraft cap (rule) | < 55 lb |
| Required aircraft (this design) | **~58.4 lb (26.49 kg)** |
| Payload / aircraft | **1.88** |
| Structure margin vs 55 lb | **−1.58 kg (−3.5 lb)** |
| Feasible under cap? | **No** (accepted for this architecture) |
| Course | 4+1 nmi @ 250 ft |
| Mission time | 16.5 min (limit 30) |
| Design cruise | 21.4 kt |
| Battery | 8.15 kg (energy-limited), ~1696 Wh elec |
| Propulsion (2 motors + ESCs) | 9.35 kg |
| Avionics | 1.0 kg |
| Structure required | 7.98 kg (×1.10 contingency) |

### Structure breakdown

| Line | kg |
|------|-----|
| Blades | 2.24 |
| Hubs | 0.65 |
| Mast / driveline | 0.87 |
| Frame | 2.33 |
| Gear / attach | 1.16 |
| Contingency | ×1.10 on bare |

---

## 2. Coaxial rotors & blades

| Item | Freeze |
|------|--------|
| Radius / diameter | 1.090 m / 2.181 m |
| Disk loading | 110 N/m² per rotor |
| Tip speed / Mach | 160 m/s / 0.47 |
| RPM | 1401 |
| κ / FM booked | 1.280 / 0.735 |
| Hover shaft power | 9.59 kW (4.79 / 4.79) |
| Continuous torque U/L | **32.7 / 32.7 N·m** |
| Blades per rotor | 2 |
| Chord (root→tip) | 90.9 → 41.3 mm |
| Taper | 2.2:1 |
| Twist | Hyperbolic washout 12° |
| Tip pitch U/L (fixed) | 8.5° / 9.0° |
| Solidity | 0.0328 |
| \(C_T/\sigma\) | 0.121 |
| BEM power check | 1.733 ≤ 1.741 — OK |
| Thrust split (trim) | ~0.57 upper |
| Blade mass (aircraft) | 1.94 kg build-up / 2.24 kg budgeted |

Yaw control: RPM differential (no swashplate). Pitch: novel EM actuator (envelope only).

---

## 3. AFPM motors (identical twins)

| Item | Freeze |
|------|--------|
| Topology | Dual-rotor, yokeless SMC stator |
| Tier / cooling | ADVANCED / air short-duty |
| OD / ID / λ | **153.9 / 113.9 mm / 0.74** |
| Package axial | ~80.5 mm |
| Active stack | 49.5 mm |
| Poles / \(f_e\) | 34 / 397 Hz |
| Continuous / peak torque | 32.7 / 71.9 N·m |
| Mass each | **3.65 kg** |
| Specific torque | 8.9 N·m/kg |
| \(B_g\) / \(A\) / \(J\) | 0.78 T / 34 kA/m / 10.5 A/mm² |
| DC bus | 200 V |
| Turns/coil × paths | 38 × 2 |
| \(I_{\mathrm{ph}}\) rms | 21.7 A |
| Mission winding ΔT | ~31 K (limit 110 K) |
| Shared OD | Yes |

### Pitch-web envelope (rotating)

| Item | Freeze |
|------|--------|
| Hub OD / bore | 79.8 / 72.8 mm |
| Bearings | 2× 61816-2RZ (80×100×10) + wave springs |
| Magnet ID | ~114.3 mm |
| Web radial track | **17.3 mm** |
| Arc / carriage | **~153 mm** |
| AF stack axial / mass | **TBD** |

---

## 4. Manufacturing stance

Process ceiling: 3-axis CNC, lathe, waterjet, hand winding, wet layup, catalog COTS.  
No dies, castings, EDM, filament winding, custom laminations, or VPI required for the frozen motor BOM.

Regenerate BOM: `ard-size --bom`.

---

## 5. CAD

Onshape pack under `export/` (gitignored; regenerate with `ard-size --export-step export/`).

Mate stationary + rotating fused solids with a revolute on the mast/hub axis.

---

## Change control

Any change to λ, DL, Vtip, FM, torque trim rule, or cooling mode requires:

1. CLI regeneration of mission + blades + layout  
2. Update of this freeze sheet  
3. Note in [open items](open-items.md) or a new dated report
