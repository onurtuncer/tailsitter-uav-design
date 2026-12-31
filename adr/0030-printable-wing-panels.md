# 30. Wing panels with leaning ribs and a wire slot

Status: Proposed (amends ADR-0020; ribs replaced by ADR-0031)

## Context

A review of the wing found four faults:

- The aileron servo sat in a closed pocket with nine closed walls between it
  and the fuselage. Its lead had no way out.
- The inner panel was 252 mm tall. The printer allows 250 mm.
- The ribs lay flat in the print and had nothing under them. The print check
  covered the fuselage only, so it did not report this.
- The spar bore had 0.1 mm radial clearance over 460 mm and would jam.

## Decision

1. The panel joint moves from y = 292 to 286 mm. Both panels print standing on
   their joint face, with the leading edge upright.
2. The ribs lean 45°. The first one is 1.2 mm thick and carries the retention
   tab. The others are 0.6 mm.
3. The tip is closed by a separate glued cap.
4. A straight 9 x 4.5 mm slot runs from the servo pocket through every rib. It
   leaves the wing between the spar saddle and the retention tab, and the
   lower shell has a matching opening. A 3-pin plug fits through.
   The fourth crossbeam stands behind that opening, so the plug enters the
   fuselage through the tab opening before the wing slides home, and the flat
   lead lies round the end of the beam.
5. The spar bore has 0.2 mm radial clearance, and 0.1 mm in the last 15 mm at
   each end.
6. The print check now covers the wing panels, tip caps and ailerons.

## Consequences

- The servo pocket needs print support. The pocket is open below, so the
  support comes out by hand. The check counts it as solid.
- The wing has two more printed parts and two more glue joints.
- The servo lead must be pulled in before the tip cap is glued on.
- The side on which the lead leaves the ES3352 case was not confirmed. The
  pocket has room for it at both ends.
- The 0.5 mm skin is unchanged. It is close to shear buckling at 35 m/s by
  a rough flat-plate estimate, and the strength report does not check this.
