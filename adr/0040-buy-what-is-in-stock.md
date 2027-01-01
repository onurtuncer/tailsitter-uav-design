# 40. Design around parts that can be ordered now

Status: Accepted. Changes the battery and receiver of ADR-0038.

## Context

A stock check of every shopping-list line on 1 and 2 January 2027 found the
5000 mAh battery, the RP1 receiver, the 4 mm carbon rod, the 1.5 mm carbon sheet and the foaming ASA
filament sold out at every Turkish shop we could read. The owner wants a list
that can be ordered. A delivery time of up to about four weeks is fine.

## Decision

1. **Battery: Profuse 6S 6200 mAh 45C** from Motorobit, 827 g, 160 x 50 x 47 mm.
   It is 107 g heavier, 5 mm longer and 3 mm higher than the old pack.
2. **Receiver: RadioMaster RP3 V2**, same radio link, two antennas.
3. **Wing rear pin and joint rods: 4 mm steel rod** instead of carbon, 21 g more.
4. **Jet vanes: 1.5 mm aluminium sheet** instead of carbon, 12 g more in all. A
   stalled vane carries only 3.2 N.
5. **Tailcone tongues 6 mm thick**, up from 5. The heavier aircraft put the
   bearing of joint J04 just over its limit; the limit stayed.
6. The wing moves forward to keep the balance.
7. Foaming ASA stays the wing material. White foaming PLA may be used for the
   first wing. It goes soft near 53 °C: keep it out of the sun, and print and
   break a sample first.

## Consequences

- Thrust-to-weight falls from 1.40 to 1.33; the target is 1.3.
- The pack lands with more than a third of its charge left, so it can fly longer
  than the mission needs. A 5000 mAh pack of the old size still fits the
  cradle if one comes back into stock, and then the wing position must be computed again.
- Motor heat in hover gets slightly worse; it was already a failed check for the
  thrust stand to settle (ADR-0039).
- Pixhawk 6C and the telemetry radio stay. They come on pre-order or in about four weeks.
- The MS4525DO airspeed sensor is sold out everywhere. The one that can be ordered, the
  Holybro DroneCAN sensor, is bigger and needs its own mount; it is not chosen yet.
