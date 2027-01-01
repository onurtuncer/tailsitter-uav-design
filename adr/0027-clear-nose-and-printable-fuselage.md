# 27. Clear nose, serviceable and printable fuselage

Status: Proposed (amends ADR-0020, ADR-0026)

## Context

A review of the nose and fuselage found faults that the clash and strength
checks could not see. The nose was closed, so a camera saw nothing. Only the
straps kept the battery off two steel screw heads. The payload could not be
removed without taking the frame out. The lid hooks had no room to swing in,
so the lid could not be fitted. Shells, lid, bulkhead and tailcone needed
support material inside.

## Decision

1. The nose tip is a stock 80 mm clear hemisphere, bonded to a printed ring.
   The hull radius at the joint is 40 mm, so the nose length does not change.
   Four M2 screws hold the ring. The payload has a tilting camera head.
2. The ring lip backs the shell and lid edges. Strips inside the lower shell
   back the lid edge from the ring to the longerons.
3. The lid lifts straight off. Six screws hold it: four into the longerons,
   one in the tailcone and one in the nose ring. The hooks are gone.
4. The battery tray has a forward stop.
5. The two lower payload isolators sit in keyholes in the bulkhead. Only the
   two upper screws, in reach from above, are undone to remove the payload.
6. Radio, power module and airspeed sensor are taped to the shelf from below
   and the receiver from above. Straps pass through 21 mm notches.
7. The pitot tube sits on a belly mast, 22 mm below the skin.
8. Every fuselage part fits a 220 x 220 x 250 mm bed and prints without inner
   support. `detail/printing.py` checks this layer by layer. The STL files
   stand the right way up.

## Consequences

- The outline differs from the ellipsoid by up to 5 mm over the first 40 mm.
  The drag polar has not been recomputed.
- The aircraft is about 60 g heavier, and thrust-to-weight falls accordingly.
- Dome and pitot sizes must be measured before printing the ring and mast.
- The tailcone needs 12 mm of support, standing on the bed under its lip.
- The pitot sits in flow disturbed by the body. Calibrate it in flight.
- Six screws, not five, come out to change the battery.
