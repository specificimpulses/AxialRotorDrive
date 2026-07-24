# Pitch-actuator envelope (λ trade)

**Modules:** `afpm_geometry.py` (`diameter_ratio`), `afpm_detail.sweep_diameter_ratio`, rotor carrier web in `afpm_rotor_flange.py`  
**Report:** `ard-size --lambda-trade`  
**Canvas (optional):** IDE canvas `motor-id-pitch-envelope`

## Actuator concept (program input)

- Axial-flux **linear** motor
- **Two independent carriages** (pitch mechanisms)
- **Fully in the rotating frame**

Implication: the useful volume is the **rotating carrier web** between hub OD and magnet ID — not the stationary stator bore. Hub through-bore is reserved for mast clearance and slip rings / rotary feedthrough into the rotating frame.

## Trade result

At fixed continuous torque (32.7 N·m @ 1401 rpm):

- Higher \(\lambda = D_{\mathrm{in}}/D_{\mathrm{out}}\) → larger ID, **lighter** motor (no mass/ID conflict in this band)
- Web radial width = \((\text{magnet ID} - \text{hub OD})/2\) sawtooths when catalog bearings step hub OD up
- Active radial build thins as \(\lambda\) rises; comfort floor ~20 mm

**Freeze: λ = 0.74**

| Quantity | Value |
|----------|--------|
| Active OD / ID | 153.9 / 113.9 mm |
| Hub OD / bore | 79.8 / 72.8 mm |
| Bearing | 80×100 (61816) |
| Web radial track | **17.3 mm** |
| Arc per carriage (½ circumference) | **~153 mm** |
| Motor mass | 3.65 kg |

Peaks web radial just before the next bearing step (85×110), which would shrink the track again.

## Still open

Current web thickness is **1.5 mm** structural only. The AF linear stack (magnets, airgap, windings, carriage guides) needs dedicated axial length and adds rotating mass — not yet in the vehicle budget. See [open items](../reports/open-items.md).
