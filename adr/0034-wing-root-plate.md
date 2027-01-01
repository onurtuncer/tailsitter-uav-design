# 34. Wing root plate with retention tab

Status: Proposed (amends ADR-0030, ADR-0031)

## Context

A close look at the wing root found four weak points:

- The retention tab was foamed ASA, and the nut pressed straight on it.
- The tab sits 0.15 mm below the longeron, but the spar has 0.2 mm of play. The
  tab could touch first and carry lift, which no check covered.
- The root was open. The 0.5 mm skin edge was free for up to 25 mm.
- The nut sat under the longeron, inside the fuselage. It had to be held there
  each time a wing was fitted or taken off.

## Decision

1. A 1.6 mm PETG plate is glued between the skins at the root. It replaces the
   leaning root rib and carries the spar, the rear pin and the servo lead slot.
2. The retention tab is one piece with the plate. It has an M3 heat-set insert.
3. One M3x16 per side goes in from above, through the longeron into the tab.
4. The strength report now includes the whole root load of the 2.5 g case on
   the tab.

## Consequences

- A wing comes off with one screw from above, with the lid off.
- The mass does not change: the plate weighs as much as the rib and tab did.
- There is one more glue joint. Its fit decides how square the wing sits, so it
  is glued with the spar and the rear pin in place.
