# 33. Closed aileron hinge and lined slot

Status: Proposed (amends ADR-0032)

## Context

The aileron had a V-shaped gap of about 2 mm at the hinge, above and below.
Part of the drive shaft showed in it. Air leaking through such a gap costs lift
and adds drag, and dirt could reach the shaft. The bent steel shaft also moved
directly on plastic.

## Decision

1. The aileron has a round nose of 2.45 mm radius along its full length,
   centred on the hinge pin. The skin of the aileron starts 8° behind the axis.
2. The hinge beam forms the seat for the nose, with a gap of 0.4 mm. It is flush
   with the wing from 4 mm to 1.2 mm ahead of the hinge, so the thin lips are
   PETG and not foamed plastic.
3. A hood on the hinge beam, shaped like a fourth lug, wraps the bend of the
   drive shaft. It is open only to the rear, where the bent end enters the
   aileron. An opening in the nose was tried first: it showed 0.5 mm of the
   shaft from behind, and more at full travel.
4. The slot is lined with a folded strip of 0.2 mm brass. A tube would jam: the
   bent end swings from 30° to about 24° in the plane of the aileron.
5. The bent end is 7 mm long instead of 9, to keep 0.6 mm of plastic outside
   the liner.

## Consequences

- No straight path leads through the hinge, and the shaft is covered at every
  angle. A test checks both.
- The aircraft gains about 3 g.
- The nose must turn freely in its seat. Prints that are too thick need sanding.
- The liner is glued in with the greased shaft as a spacer, which takes out
  most of the play.
