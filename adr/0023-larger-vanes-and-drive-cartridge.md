# 23. Larger vanes, vane drives in a removable cartridge

Status: Proposed (amends ADR-0004 and ADR-0020)

## Context

**The propeller reaction was never sized.** One propeller turns the airframe
with the same torque the motor gives it, about 0.45 N·m in hover. The vane
model counts only deflection authority, and the PX4 airframe file sets
`CA_ROTOR0_KM` to zero. The 20.7 mm vanes saturate near 0.11 N·m, because
the air already meets them at 10 to 24 degrees of swirl. The vehicle would
spin about its long axis.

**Jet pressure was too high.** `control_vane_design` uses the contracted wake
of a free propeller, 763 Pa. A full duct exit does not contract, which gives
about 430 Pa. It also uses a lift slope of 5.3 per radian. A plate of this
aspect ratio gives 2.6 to 3.9.

**Pitch and yaw are swapped.** Vanes T and B lie in the x-z plane, so they push
along y and turn the vehicle about z, which is yaw. The mixing matrix and the
PX4 `TRQ_P` and `TRQ_Y` entries call it pitch.

**The first detail model could not be assembled.** The servos and their strap
screws sat under a closed shell. Nothing stopped a runaway servo, and pushrod
holes alone allowed about 1 degree of play.

## Decision

1. Vanes grow to 40 x 54 mm in 1.5 mm CFRP, hinged at 25 % chord.
2. Shafts go from 3 to 4 mm on 684ZZ bearings.
3. Servos, bearings, shafts, levers and vanes sit on one printed cartridge. It
   is built and trimmed on the bench, slides in from aft past the stator tubes
   and is held by four M3 screws. The shafts enter through open slots.
4. Printed columns stop each lever at 25 degrees. The controller limits at 20.
5. Pushrod holes are 1.52 mm for 1.5 mm wire. The wire has plain 90 degree ends
   and snap keepers, so it drops in after the servo arm is screwed on.
6. The shaft is round at the lever. Its set screw locks the vane at any angle,
   which sets neutral. A screw-on rod connector was rejected: the common 1.5 mm
   type is about 10 mm tall and 4 mm is free under the housing.

## Considered and not used

Twelve fixed swirl fins behind the propeller. By a cascade estimate they would
cancel the reaction. They were drawn and then removed: the vehicle's
aerodynamic design was done without them.

## Consequences

- **The propeller reaction is still not held.** All four vanes at full travel
  give about 0.22 N·m against 0.45 N·m, and that leaves nothing for pitch and
  yaw. The hover check fails on purpose and a test pins it. It must be closed
  before free flight.
- Mass and CG change; see the generated reference. The strut tubes go from
  10 x 8 to 10 x 7 to keep the duct mode clear of shaft speed.
- **Hover in wind is still weak.** The duct swallows about 0.94 kg/s, and
  turning a crosswind into the duct makes a moment the vanes must hold. All
  the travel is used at roughly 2 to 4 m/s. The arm of that force is an
  estimate. More vane area, or a second row of vanes, is needed for 5 m/s.
- Open work: correct jet pressure, lift slope and axis names in
  `control_vane_design`, then the PX4 file. They are unchanged here.
