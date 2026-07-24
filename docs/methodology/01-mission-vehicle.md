# Mission & vehicle sizing

**Module:** `sizing.py`, `darpa_lift.py`, `trades.py`  
**Report:** `ard-size`

## Purpose

Close a mass budget for the Lift Challenge at fixed payload and aircraft *cap*, then declare feasible only if required aircraft mass stays under the cap with positive structure margin.

## Mission model

- Payload qualify: 110 lb  
- Aircraft weigh-in cap: 55 lb (program rule)  
- Course: 4 nmi loaded + 1 nmi unloaded @ 250 ft AGL, ≤30 min  
- Hover thrust: (payload + aircraft) × g × hover margin (1.12)

Design cruise speed is backed out so the course completes within the design time. Electrical energy and peak power size the battery (energy vs power limited — take the max).

## Mass budget loop

Iterate battery mass until energy/power demands converge:

```
hover thrust → coax aero → motor pair → structure → mission energy → battery
→ used = batt + prop + avionics + structure (+ oil loop if any)
→ margin = aircraft_cap − used
```

When margin is negative, the report still shows the **required** aircraft mass (= used) and the payload/aircraft ratio that would result if the cap were waived. That is how we quote **1.88**.

## Feasibility flags

All must pass for `feasible = True`:

- Structure margin ≥ 0 (under 55 lb)
- Mission time ≤ 30 min
- Motor thermal OK for the chosen cooling mode
- Payload/aircraft ≥ 2.0 (program goal — currently fail)

## Frozen aero design point

Retraction after BEM + equal-torque corrections (trade surface flat ±0.1 kg):

| Parameter | Value |
|-----------|--------|
| Disk loading (per rotor) | 110 N/m² |
| Tip speed | 160 m/s |
| Booked FM | 0.735 |
| Design time | 14 min (mission completes ~16.5 min) |

Source dict: `REFINED_2TO1` in `sizing.py`.
