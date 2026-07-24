# Physical layout & buildability

**Modules:** `afpm_layout.py`, `afpm_stator_coil.py`, `afpm_rotor_flange.py`, `afpm_bom.py`, `afpm_cad_step.py`  
**Reports:** `--afpm-layout`, `--stator-coil`, `--rotor-flange`, `--bom`, `--export-step`

## Radial stack (single source of truth)

Under the active ID, ordered outward from mast:

```
mast → hub bore → hub OD → bearing bore → bearing OD → carrier ID → active ID → magnets → active OD → housing/fins
```

Bearings snap to catalog slim deep-groove sizes (618xx). Largest bore that fits carrier OD and leaves hub wall + mast clearance wins. Frozen: **2× 61816-2RZ (80×100×10)** with wave-spring preload.

## Stator / coil

- 36 SMC segments (CNC from prototyping block — no mold tooling)
- Thin bobbins; concentrated coils, turns stack **axially**, layers build **circumferentially** into the side window
- Coil packer tries strand orientations; may relax \(J\) slightly if needed — frozen point packs at 10.5 A/mm², ~51% fill

## Rotor

- 4130 steel yoke carriers (waterjet + lathe): thick under magnets, thinned **web** to hub
- N42SH sectors, epoxy + CFRP hoop wrap
- Al7075 hub sleeve + prop flange (6× M5)
- Mast carrier flange (6× M4) reacts stator torque to the mast — **stationary**

## Process ceiling

Explicitly excluded: dies, castings, EDM, filament winding, custom stamped laminations, vacuum impregnation. BOM generator flags every line against that ceiling.

## CAD / Onshape

`--export-step` writes:

- `*_stationary.step` / `*_rotating.step` — fused solids for revolute mate
- `*_full.step` — exploded multi-part
- `*_ONSHAPE.txt` — import notes

Pairwise solid intersection on unique leaves is held to bond-overlap only (~few mm³).
