# 22. The frozen motor cannot hover the vehicle

Status: Proposed (amends the ADR-0003 hardware and the ADR-0011 freeze)

## Context

`cots_selection` filters motors on power and cell count. It never checks
speed. The frozen SunnySky X4120 KV465 reaches about 10 000 rpm on 6S with
no load. A vendor static test of an 8060 three-blade propeller gives a
thrust coefficient near 0.15, so that speed yields about 9 N against a
weight near 25 N. Hover needs about 16 700 rpm. The empirical law
`rpm_from_diameter` returns about 12 200 rpm, which is also too low.

The maker's data for the X4120 class (49.7 mm diameter, 292 g) also differ
from the catalogue entry (46 mm, 283 g).

The exported rotor is also the wrong hand. For the ADR-0017 rotation
(+x, clockwise from aft) `cad/prop_rotor.py` places the leading edge aft of
the trailing edge, so the blade meets the air at -20 to -33 degrees and
pushes the aircraft backward. The guard in `tests/test_prop_geometry.py`
takes chord angle minus wind angle, which has the sign reversed, and accepts
anything from 0 to 150 degrees.

## Decision

- The detail design uses a 2812-class 1100 KV motor (EMAX Pro 2812, about
  80 g with leads) and a Gemfan 8060-3 propeller (11.9 g, 5 mm bore).
- Rotation follows ADR-0017. Seen from aft the shaft turns clockwise, which
  tends to loosen a right-hand nut, so the nut is a nyloc and the friction
  drive is checked at half preload.
- The conceptual pipeline and its regression pins stay as they are until
  this record is accepted.

## Consequences

- The motor is about 200 g lighter.
- Thrust-to-weight is only about 1.15 at the battery's 60 A limit, without
  crediting the duct. A thrust-stand test with the real duct comes before
  any airframe build.
- Hover draws about 44 A by the same test data, against 33 A in the
  sizing. With the ADR-0014 pack model (90 mOhm, 40 C ambient) the pack ends
  the mission near 80 C, about 20 C over its limit. The hover time, the
  pack or the all-up mass has to change before flight.
- The rotor STEP and the `rotation_axis` sent to Aeolion disagree. Fix one
  before running the propeller CFD or trusting swirl and thrust signs.
- Open work: add a speed check to `cots_selection`, replace the RPM law, and
  re-run the vibration stage near 280 Hz.
