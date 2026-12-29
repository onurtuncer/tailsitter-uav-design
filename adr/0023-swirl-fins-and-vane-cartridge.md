# 23. Swirl fins behind the propeller, vane drives in a removable cartridge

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

1. Twelve fixed fins, 25 mm long, stand between the propeller and the vanes.
   The nose follows the local swirl. The tail is overturned 6 degrees, so the
   air leaves straight. They are printed with the centerbody.
2. Vanes grow to 40 x 54 mm in 1.5 mm CFRP, hinged at 25 % chord.
3. Shafts go from 3 to 4 mm on 684ZZ bearings.
4. Servos, bearings, shafts, levers and vanes sit on one printed cartridge. It
   is built and trimmed on the bench, slides in from aft past the stator tubes
   and is held by four M3 screws. The shafts enter through open slots.
5. Printed columns stop each lever at 25 degrees. The controller limits at 20.
6. Pushrod holes are 1.52 mm for 1.5 mm wire.

## Consequences

- The straightener works at any throttle, because the exit angle depends on the
  fin tail and hardly on the incoming swirl. Trim stays under 5 degrees across
  the deviation band used.
- Mass rises by about 60 g and the CG moves aft by 9 mm. The heavier module
  lowers the duct mode, so the strut tubes go from 10 x 8 to 10 x 7.
- **Hover in wind is still weak.** The duct swallows about 0.94 kg/s, and
  turning a crosswind into the duct makes a moment the vanes must hold. All
  the travel is used at roughly 2 to 4 m/s. The arm of that force is an
  estimate. More vane area, or a second row of vanes, is needed for 5 m/s.
- Fin angles come from a cascade rule, not from CFD or test. Measure the
  torque left over on the thrust stand and trim the fin tails to suit.
- Open work: correct jet pressure, lift slope and axis names in
  `control_vane_design`, then the PX4 file. They are unchanged here.
