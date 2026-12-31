# 31. Geodetic wing ribs

Status: Proposed (amends ADR-0030)

## Context

The wing skin is 0.5 mm foamed ASA. With parallel ribs it rests on strips about
45 mm wide that run the full depth of the wing. A thin skin on long strips
ripples and wrinkles early.

`scripts/compare_wing_ribs.py` compares rib layouts with a shell model of the
half wing. Mass is for both wings, relative to parallel ribs.

| Layout | Mass | Tip twist, 35 m/s | Ripple, 35 m/s | Torsion wrinkles at | Bending wrinkles at |
|---|---:|---:|---:|---:|---:|
| Parallel leaning ribs | 0 g | 1.1° | 0.8 mm | 44 m/s | 1.5 g |
| Parallel, 0.6 mm skin | +20 g | 1.0° | 0.6 mm | 57 m/s | 2.0 g |
| Geodetic, 50 mm | +16 g | 0.7° | 0.3 mm | 86 m/s | 2.3 g |
| Geodetic, 60 mm, 0.4 mm skin | -10 g | 0.9° | 0.8 mm | 55 m/s | 1.3 g |

The aircraft mass now takes the wing panels from a closed mesh. The CAD
kernel read their volume 2 to 4 % high.

## Decision

1. Two families of full-depth 0.5 mm ribs run at 45° to the span and cross at
   90°. Each family repeats every 50 mm along the span.
2. The leaning root rib stays, because the retention tab grows out of it.
3. The flat glue faces at the joint, the wire slot, the spar fit and the tip
   cap of ADR-0030 stay. The ribs stop 2.3 mm short of the cap for its rim.
4. The strength report gains a hand check of skin wrinkling in shear.

## Consequences

- The panels still print standing on the joint face without inner support.
- The aircraft gains about 16 g, and thrust-to-weight falls by about 0.01.
- There are many thin crossing walls. Expect a longer print and some stringing.
- In bending the skin can still wrinkle just below the 2.5 g limit load. The
  spar is sized to carry that load without the skin.
- The shell model matches two textbook plate cases within 2 %. It leaves out
  the wire slot, the servo pocket and the root cut-out, and the stiffness of
  the foamed plastic is assumed. Use it to compare, not to predict.
