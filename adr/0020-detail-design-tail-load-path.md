# 20. Detail design: the vane group hangs on the duct

Status: Proposed

## Context

The conceptual CAD places a full-section rotating collar between the
tailcone and the exhaust centerbody. The centerbody, four vanes and four
servos touch only the aft end of the fuselage, so nothing stationary can
hold them once the propeller turns. An interference run on the exported
parts also found the rotor overlapping the tailcone, the centerbody and
every vane servo.

Three more layout faults block a build:

- The 72 mm wide battery does not pass flat between longerons at
  0.35 D, which leave 67 mm.
- Crossbeam 3 crosses the wing spar.
- One round spar tube carries the wing with nothing to stop it rotating.

## Decision

1. **Tail load path.** Two diagonal carbon tubes (10 x 7) pass right
   through the tailcone and end in blocks on the duct. Two more pass
   through the centerbody behind the propeller. The duct joins them.
2. **Blades alone cross the gap.** The propeller's own 15 mm hub sits on the
   motor shaft. The tailcone and centerbody stop short of the blades.
3. **Splayed legs** (8 x 6 tube, 218 mm foot radius) plug into the same
   duct blocks as the strut tubes.
4. **Longerons move outboard** to y = +/-44.5 mm. The battery lifts straight
   up and out with the lid off.
5. **Everything transverse passes under the longerons:** crossbeams, spar
   and a 4 mm rear pin that takes wing torsion.
6. **The lid hooks on one side and screws on the other.** This replaces the
   hinge strip of ADR-0010 and removes its hardware.
7. The model lives in `src/conceptual_design/detail/` and reads
   `config/detail_design.yaml`. It is downstream only (ADR-0001): it changes
   no conceptual output.

## Consequences

- The fuselage grows from 533 to 560 mm at the same 106.6 mm diameter.
- Changing the propeller means pulling the two stator tubes.
- The spar becomes one uncut 1 m tube, so the wing halves come off but the
  spar stays 1 m long in transport.
- Duct and wing come out heavier than their conceptual allocations. See the
  parts table in `docs/detail-design/reference.md`.
- CFD and the PX4 values still describe the conceptual geometry.
