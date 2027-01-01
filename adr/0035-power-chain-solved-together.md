# 35. Battery, motor and propeller chosen together

Status: Proposed (amends ADR-0022, ADR-0029)

## Context

A review in January 2027 found that the thrust-to-weight of 1.27 held only for
a nearly full battery. The check used one battery voltage for the whole flight
and ignored the voltage lost in the motor.

- Six Molicel P50B cells sag to about 17 V at landing. They limit the
  thrust-to-weight to about 1.1 with any motor, and the 1100 KV motor in the
  parts list would reach 0.9 to 1.0.
- The cells reach 81 to 97 °C on a 20 °C day. The maker stops discharge at 80 °C.
- No data showed that the motor survives hover power for a full climb.
- The parts list had no supply for the seven servos, no main plug and no switch.

## Options

| Option | Mass | Thrust-to-weight at landing | Why not |
|---|---|---|---|
| Same cells, better motor and propeller | 2.4 kg | 1.25 at best | Pack near 78 °C on a 40 °C day |
| Six low-resistance 4 Ah cells | 2.4 kg | about 1.3 | Mission uses about 90 % of the energy |
| **6S 5 Ah LiPo, 3115 1200 KV, flatter propeller** | 2.7 kg | 1.46 | Chosen |

## Decision

1. Propeller: HQProp 8x4.5x3. Hobbywing measured 2211 g for 644 W with it. The
   8x6 needs about 800 W. It also takes less torque, which helps in hover.
2. Motor: 3115 size, 1200 KV, 24 mΩ. A motor of this size is run at 1003 W for
   127 s by its maker. Hover needs about 880 W for 80 s.
3. Battery: 6S 5000 mAh LiPo, 720 g, sold by several Turkish shops.
4. The pack hangs 9 mm lower in a printed cradle between the longerons. This
   puts the CG on the thrust line. The cradle replaces the front crossbeam and
   the avionics shelf.
5. A 5 A regulator feeds the servos. An XT60 plug in the belly is the last
   connection, made with the lid closed.
6. `detail/power.py` solves pack, motor and propeller together over the
   mission. The target of 1.3 now applies at landing.
7. M3 rivet nuts are 9 mm long and do not fit in the 8 mm tube. Aluminium nut
   blocks, bonded inside the longerons, replace them.

## Consequences

- Mass rises from 2.29 to 2.70 kg. Landing and wing margins fall but stay positive.
- There is thrust for about 0.3 kg of payload, but no space is set aside for it.
- The battery check has about 8 % in hand. Cruise drag is an estimate.
- These values are assumed and must be measured: pack resistance, motor voltage
  loss, servo stall current and motor temperature. A thrust stand run comes
  before any flight.
- On a full battery the speed controller sets the limit, not the voltage. Full
  throttle would push about 92 A through the motor against a rating of 80 A. The
  flight controller must cap the throttle at 89 % until the pack drops. The
  thrust figures above already respect the limit.
- The Hobbywing XRotor 3115 1050 KV was checked as an easier motor to buy. Its
  lower speed leaves 1.24 times the weight at landing, below the target of 1.3.
- The propeller reaction and the crosswind target in hover stay open.
