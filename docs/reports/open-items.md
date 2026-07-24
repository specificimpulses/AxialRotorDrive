# Open items

**Owner:** Chief Engineer  
**Last updated with:** λ = 0.74 freeze, vehicle ratio 1.88

Prioritized for the next design gate. Items marked **decision** need PM input; others are engineering follow-through.

---

## P0 — Pitch system (critical path for the novel actuator)

| ID | Item | Notes |
|----|------|-------|
| P0.1 | AF linear motor conceptual design on carrier web | Magnets, winding, airgap(s), two carriages, stroke vs pitch linkage |
| P0.2 | Axial stack length & rotating mass add | Fold into package axial and vehicle mass; may move margin |
| P0.3 | Carriage guides / anti-rotation / fail-safe | Rotating-frame reliability |
| P0.4 | Slip rings or wireless power/data | Hub bore Ø73 mm reserved; concept not selected |
| P0.5 | Integration with blade pitch horns | Kinematics from carriage motion → blade pitch |

**Decision:** Authorize P0 packaging study as next funded task (recommended in executive debrief).

---

## P1 — Close or consciously waive residual vehicle gap

| ID | Item | Notes |
|----|------|-------|
| P1.1 | **Decision:** accept 1.88 baseline | vs reopen 2:1 under 55 lb |
| P1.2 | If reopen: oil-cooling trade with pump/HX mass | Was previously net-negative; re-check at λ=0.74 |
| P1.3 | If reopen: ESC mass reduction (COTS survey) | ~2.05 kg today |
| P1.4 | If reopen: NEXT_GEN magnet tier | Mass vs cost/availability |

---

## P2 — Verification & drawings

| ID | Item | Notes |
|----|------|-------|
| P2.1 | Hover prop-wash thermal spot-check | Model assumes 100 W/m²K-class convection |
| P2.2 | Blade drawing package | Geometry frozen; molds/spars not drawn |
| P2.3 | Motor detail drawings from layout tables | CadQuery STEP is visualization / mate aid |
| P2.4 | Bearing life / preload under flight loads | Catalog size frozen; duty cycle TBD |
| P2.5 | Coax interference flight-trim plan | Equal-torque hover; climb/transition TBD |

---

## P3 — Model hygiene

| ID | Item | Notes |
|----|------|-------|
| P3.1 | Fold pitch-actuator mass into `size_darpa_lift` when known | Keep freeze sheet and CLI consistent |
| P3.2 | Optional: commit regenerated Onshape notes (not STEP binaries) | STEP remains gitignored |
| P3.3 | Keep docs numbers synced after any `REFINED_2TO1` edit | Prefer CLI paste over hand edits |

---

## Explicitly out of scope (for now)

- Swashplate mechanical pitch  
- Geared speed reducer between motor and rotor  
- Oil loop unless P1 reopens 2:1  
- Custom SMC mold tooling (CNC block path is the freeze)
