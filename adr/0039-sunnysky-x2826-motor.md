# 39. SunnySky X2826 1080 KV motor and a longer tail

Status: Accepted. Closes the motor question of ADR-0038.

## Context

The 3115 1200 KV motor of ADR-0035 has no seller in Turkey. Of the options in
ADR-0038, the owner chose the SunnySky X2826 1080 KV, which Orbi Elektronik has in
stock. The maker's table gives 20 mΩ, 171 g, 950 W and 60 A for 30 s. It allows
3 or 4 cells; the aircraft uses 6.

The motor is an aeroplane motor. Its fixed end carries the mounting holes, the
wires and the shaft. The propeller goes on an adapter bolted to the spinning
end. It is 19 mm longer than the old motor, and the adapter adds 8 mm.

## Decision

1. **Mount the fixed end on the motor plate.** Cut the shaft from 18 to 7 mm,
   because a strut rod crosses in front of the plate. Two holes sit 19 mm apart and two 25 mm.
2. **Move everything behind the propeller 27 mm aft**: centerbody, vanes, rear
   of the duct and feet. The struts, the leg roots and the tailcone stay.
3. **Cap the motor at 18 100 rpm.** A full 4-cell pack could spin it at 18 144,
   so the motor never turns faster than its maker allows. The cap also keeps
   the current of a full battery in hand.
4. **Open the propeller bore from 5 to 6 mm** and hold it with an M6 nyloc nut at
   2.5 N·m instead of the spinner nut.
5. The wing moves 9 mm aft to keep the balance.

## Consequences

- Thrust-to-weight is 1.40 on a full battery and 1.38 at landing; the target is 1.3.
- **A new check fails: motor heat.** Hover needs 51 A for 80 s. The maker's 60 A for
  30 s holds the same heat as 51 A for 41 s. The duct blows on the motor, and its
  gain is not counted, so the motor may still pass. The
  thrust stand must show it: the can must stay below 90 °C after 80 s of hover.
- Running a 4-cell motor on 6 cells is outside the maker's rating and may void
  its warranty. Never run it at full throttle without a propeller: it would
  pass 27 000 rpm.
- The hole pattern comes from the sister motor X2820, and the size of the adapter
  is a guess. Measure both before printing the duct or drilling the plate.
- Four legs of 254 mm no longer fit in one metre of tube.
