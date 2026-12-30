# 25. Duct encloses the vanes

Status: Proposed (corrects the detail design of ADR-0020 and ADR-0023)

## Context

The vehicle is a ducted fan with its jet vanes in the duct exit (README,
ADR-0004). In the detail design the duct ended at station 607, right behind
the stator tubes, and the vanes stood at 610 to 650, in the free jet.

## Decision

1. The duct runs to station 656. It now covers the vanes and the tail fairing.
   Only the 1 mm skin is longer; the strut and stator rails still end at 607.
2. Bore and outlet area do not change.
3. The legs reach 49 mm further down, so the outlet stays 87 mm above ground.
4. The strut tubes go from 10 x 7 to 10 x 6 to keep the duct mode clear of
   shaft speed.
5. The printed duct is 74 % full, not 56 %: the skin is solid.

## Consequences

- Duct length is 153 mm, 0.75 of the propeller diameter. The conceptual design
  uses 0.45 (`duct_chord_ratio`), so its duct drag, mass and moment differ.
- The vehicle is heavier and the CG moves aft; see the generated reference.
- The wing follows the CG aft. Crossbeam 4 moves behind the tail joint screws,
  and the tail tongues start at station 398, to make room for the wing pin.
- Vane tips run 3 mm from the wall. This may help vane lift. The hover check
  takes no credit for it and still fails.
- The cartridge still slides out aft, through the open outlet.
