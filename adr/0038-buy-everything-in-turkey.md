# 38. Buy everything from sellers in Turkey

Status: Accepted. The motor was settled in [ADR-0039](0039-sunnysky-x2826-motor.md).

## Context

Every part must come from a seller in Turkey. Six lines of the shopping list were
imports: motor, both propellers, speed controller, receiver and foaming
filament. No Turkish seller was found for the 10 x 6 mm carbon tube. Shops were checked on
1 January 2027.

## Decision

1. **Struts: solid 10 mm carbon rod**, sold by Kompozitshop. It uses the same holes.
   The 10 x 8 tube is strong enough, but with it the duct could shake from 284 Hz,
   below full throttle at about 305 Hz.
2. **Propeller: HQProp Cine8 8x4.5x3**, sold by Karbondrone. It is the propeller
   the power model is based on. Hub size and mass are corrected to 18 x 9 mm and 15.5 g.
   The flatter Gemfan 8040 is easier to find, but in the vendor's table it makes about a
   third less thrust at the same speed.
3. **Speed controller: SkyWalker 80 A**, sold by Motorobit. It is 85 x 40 x 17 mm, so
   the cold plate grows from 80 to 101 mm.
4. **No telemetry from the speed controller.** No seller in Turkey was found with a
   single 80 A controller that reports rpm. This departs from ADR-0011 for the
   detail design. The power module gives voltage and current. PX4 can track
   the vibration peak from its own gyro data.
5. **Receiver: RadioMaster RP1 V2** from Robocombo.
6. **Foaming filament: an ASA that foams**, such as Bambu Lab ASA Aero. Its
   printed strength must be measured first; the values in the config are estimates.

## Motor options

Both options use the 6S pack. Thrust-to-weight must be at least 1.3 at landing.

| Motor | In Turkey | At landing | Problem |
|---|---|---|---|
| 3115 1200 KV (in the design) | not found | 1.41 | Import |
| Hobbywing 3115 1050 KV | Robotzade, sold out | 1.21 | Short of the target |
| SunnySky X2826 1080 KV | Orbi, in stock | 1.32 to 1.49, estimated | Maker allows 3-4S; 19 mm longer, other mount |
| Hobbywing 3115 900 KV | F1depo, in stock | about 1.0 | Cannot hover safely |
| BrotherHobby 2812 1115 KV | Robotsepeti | about 1.1 | Too weak, and small for the hover heat |

A shorter flight does not rescue the 1050 KV motor: cutting cruise from 15 to
3 minutes adds only about 0.04. The resistance of the X2826 is not published, so
its range covers 16 to 24 mΩ.

## Consequences

- Mass rises from 2.696 to 2.766 kg and the CG moves 1.9 mm aft. Thrust-to-weight at landing
  falls from 1.46 to 1.41, and the battery lands at 23 % charge, not 26 %.
- The bearing of the strut in the duct block has the least margin, +0.08.
- The servo wires can no longer run inside the struts. They are taped along the aft
  side and enter through the cooling slots of the tailcone.
- The struts are stiffer, so the duct still shakes only above full throttle.
- The propeller and the filament are scarce. Order the propeller first.
