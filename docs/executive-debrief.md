# Executive debrief — AxialRotorDrive

**From:** Chief Engineer  
**To:** Project Manager  
**Subject:** Design status after motor reconciliation, blade pass, and pitch-envelope freeze  
**Configuration authority:** `docs/reports/current-configuration.md`  
**Reproduce:** `ard-size` / `ard-size --blades`

---

## Bottom line

We have a coherent, buildable coaxial direct-drive AFPM design that clears the physics and manufacturing screens we set. It does **not** close the DARPA 2:1 payload-to-aircraft ratio under the 55 lb aircraft cap.

| Metric | Target | Frozen result |
|--------|--------|----------------|
| Payload / aircraft | ≥ 2.0 | **1.88** |
| Aircraft mass | < 55 lb | **~58.4 lb** required |
| Structure margin vs 55 lb | ≥ 0 | **−1.58 kg (−3.5 lb)** |
| Mission time | ≤ 30 min | 16.5 min — OK |
| Motor thermal (short duty) | ≤ 110 K rise | ~31 K — OK |
| Buildability | No exotic process | Met (CNC / waterjet / hand wind / COTS) |

**Recommendation:** accept **1.88** as the program baseline for this architecture (direct-drive, air-cooled AFPM, fixed-pitch blades with rotating EM pitch actuator TBD). Closing the remaining ~3.5 lb requires an architecture change (cooling, magnet tier, ESC mass, or gearing) — not more optimization of the current point.

You already indicated 1.85 was acceptable; we are slightly ahead of that bar.

---

## What we set out to do

Size a coaxial heavy-lift drone for the Lift Challenge:

- 110 lb payload, aircraft under 55 lb (2:1)
- Direct-drive AFPM on a common mast (no gearbox)
- Air cooling only for a short sortie
- Standard job-shop manufacturing
- Room in the motor ID for a novel **rotating-frame** electromagnetic pitch actuator (axial-flux linear motor, two carriages)

---

## What we learned (in order)

### 1. Early motor mass was wrong — and optimistic

Several compounding errors understated motor mass: torque double-counting on a yokeless dual-gap machine, coil arc-length and packing bugs, and aluminum “carriers” that cannot be the magnetic return path. After reconciliation, analytic and part-by-part masses agree to ~1–2%. The honest motor is heavier than the first pitch charts showed. That is closed.

### 2. Coax yaw trim forces equal motor torque

With no tail rotor, hover trim is **equal shaft torques**, not equal thrusts. Thrust shifts toward the upper rotor (~57/43). Consequence: upper and lower motors are **identical twins** at 32.7 N·m continuous — which simplifies tooling, BOM, and the shared-OD packaging.

### 3. Figure of merit 0.72 was slightly conservative

A BEM blade pass at the design point delivers power inside the κ/FM envelope (ratio 1.733 vs budget 1.741). We booked FM = 0.735. Blade structural mass (~1.94 kg aircraft) undercuts the old disk-area guess; structure model recalibrated.

### 4. Disk loading / tip speed re-trade moved the aero point

Optimum (flat surface) is **DL = 110 N/m², Vtip = 160 m/s** (Ø2.18 m, 1401 rpm), not the earlier denser/faster point.

### 5. Pitch actuator packaging drove motor λ

The actuator is fully in the **rotating frame** on the steel carrier web (hub OD → magnet ID), with two independent AF linear carriages. Hub bore is for mast clearance and slip rings only.

Raising λ grows that web **and** lightens the motors — until catalog bearing steps sawtooth the web width. Freeze: **λ = Din/Dout = 0.74** (17.3 mm web radial, ~153 mm arc per carriage, active radial build 20 mm).

---

## Frozen hardware picture

- **Rotors:** 2 blades each, chord 91→41 mm, fixed tip pitch 8.5°/9.0° U/L, RPM differential for yaw
- **Motors:** dual-rotor AFPM, SMC segmented stator, N42SH magnets, 4130 steel yokes, Al7075 hub, 2× 61816-2RZ bearings, 200 V bus
- **Envelope:** Ø153.9 / 113.9 × ~80.5 mm package, 3.65 kg each
- **CAD:** Onshape STEP pack (stationary / rotating / full) regenerable via `--export-step`
- **BOM:** 3-axis CNC, lathe, waterjet, hand winding, COTS bearings — no dies, EDM, or custom laminations

Details: [current configuration report](reports/current-configuration.md).

---

## Risk register (program-level)

| Risk | Severity | Mitigation / status |
|------|----------|---------------------|
| Miss 2:1 under 55 lb | Accepted for this architecture | Ratio 1.88; reopen only with architecture change |
| Pitch actuator axial mass not in budget | Medium | Envelope frozen; stack mass/length still open — see open items |
| Short-duty thermal assumes prop wash | Medium | ΔT ~31 K vs 110 K limit; verify wash in hover test |
| Coil J can relax to ~13 A/mm² in packer | Low | Frozen point runs ~10.5 A/mm²; monitor if OD shrinks |
| Slip rings / rotary feedthrough | Medium | Bore Ø73 mm reserved; not designed |
| Coax interference model empirical | Low–Med | BEM wake model corroborates power; flight trim TBD |

---

## Decisions needed from you

1. **Accept 1.88 as the vehicle baseline** for this architecture (recommended).
2. **Authorize pitch-actuator packaging study** next (axial stack on prop-side carrier web + rotating mass add + slip rings) — this is the critical path for the novel pitch system.
3. **Defer** oil cooling / next-gen magnet trades unless you reopen the 2:1 goal under 55 lb.

---

## What “done” looks like for the next gate

Before we call the motor/airframe package build-ready:

- [ ] Pitch AF linear motor conceptual envelope (axial length, mass, carriage stroke) folded into rotating mass and package axial
- [ ] Slip-ring or wireless power/data concept through hub bore
- [ ] Blade mold / spar drawing package (geometry frozen; drawings not started)
- [ ] First article motor stack on the current OD/ID freeze

Until then, regenerate all numbers from the CLI; do not treat chat transcripts as configuration authority.
