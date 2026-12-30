# 28. Servo-tilted nose camera

Status: Proposed (amends ADR-0027)

## Context

The payload was a 500 g placeholder. The user wants a camera that can be bought
in Turkey, looks forward and down, and is turned by a servo. A gimbal camera
that fits the 80 mm dome was not found in Turkish shops.

## Decision

1. The camera is a Waveshare IMX219 board, 25 x 24 mm. The -77 lens is
   preferred because the servo does the pointing. The -120 has the same board.
2. An EMAX ES3352 servo, the same type as on the vanes, turns the camera from
   0 deg (forward) to 90 deg (down). Lever, rod and arm form a parallelogram,
   so camera angle equals servo angle.
3. Camera, servo and a Raspberry Pi Zero 2 W sit on one printed frame. Four M2
   screws hold it in the nose ring, so the nose comes off as one unit.
4. The rest of the 500 g stays reserved in the payload bay behind it.

## Consequences

- Straight down, the rear edge of the picture shows a little of the nose ring.
  Up to 80 deg the view is clear.
- The camera is not on rubber mounts. The pivot arms are ribbed to stay above
  the rotor frequency. Check the picture for wobble on the first run-up.
- The weight saving cannot be used yet. Without the reserved mass the centre
  of gravity moves aft, and the wing cannot follow: the tailcone and the duct
  are in the way. The battery and frame layout must change first.
- Board hole pattern, lens position and servo tabs must be measured.
- Pictures are stored on board. There is no live video link.
