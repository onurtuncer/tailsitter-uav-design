# 32. Aileron drive inside the wing

Status: Proposed (amends ADR-0024, ADR-0030; hinge gap, bend length and slot changed by ADR-0033)

## Context

The first aileron drive had an outside push-rod. The rod and horn stood 6 to
8 mm below the wing. The horn was a loose tab in a glued slot, the aileron hung
on two tiny glued hinges, and the servo arm was a stub with no fixing shown.

## Options

| Option | Outside the wing | Joints to keep free of play |
|---|---|---|
| Push-rod with a fairing | A bump about 6 mm high | Two |
| Push-rod inside the wing | Nothing | Two, on arms under 3 mm long at the hinge |
| Bent shaft (rotary drive) | Nothing | One |

The wing is 5.7 mm thick at the hinge, so an inside push-rod has almost no
leverage there.

## Decision

1. A 2 mm spring-steel shaft runs from the servo to the hinge, sloped 3.8°. Its
   last 9 mm are bent by 30° and move in a flat slot in the aileron. The bend
   lies on the hinge axis: tan(aileron) = tan(30°) x sin(shaft).
2. The servo's own two-sided arm sits in a slot of a printed coupler and is
   held by two M2 screws. An M2 set screw in a brass insert holds the shaft on
   a filed flat.
3. A printed hinge beam is glued between the wing skins. It carries the shaft
   bearing and three lugs. One 2 mm steel pin runs through the lugs and the
   aileron and is closed in by a set screw at the tip.
4. The aileron is one PETG print with a round nose on the hinge axis. Foamed
   plastic would wear at the slot and the pin.
5. The servo cover follows the lower surface. Its four screw heads are sunk.

## Consequences

- The outline of the wing is clean, and the aileron comes off with one pin.
- The aircraft gains about 22 g. Thrust-to-weight falls to 1.27.
- The servo turns 39° for 20° of aileron, which halves the effect of gear play.
  The slot adds about half a degree each way.
- The aileron comes off before the servo can be changed.
- The bend must be made accurately. Make it with an inside radius of 2 mm
  and check it against the drawing at full size.
- The length and hole positions of the ES3352 arm were not confirmed. Measure
  the arm before printing the coupler.
- Flutter was not analysed. The aileron is not mass-balanced.
