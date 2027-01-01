# How to test the drive on a thrust stand

The model in `detail/power.py` rests on a bench table of a different motor and
on estimated resistances. This test replaces them with measurements of your own
motor, propeller, duct and battery. It also measures how much propeller torque
the vanes can cancel.

Do it before you print the large parts.

## Safety

- Two people: one at the throttle, one at the battery plug. Nobody else in the room.
- Stand at least 5 m away, in front of or behind the stand. Never stand in the
  plane of the propeller: a broken blade flies out sideways. Put a plywood
  screen on both sides.
- Wear safety glasses and hearing protection. Clear the floor for 2 m around.
- Propeller off for steps 1 to 3 of section 2. Use the arming plug: no plug, no
  one's hand in the duct. Pull the plug before you touch anything.
- Set the throttle to fall to zero when the signal is lost. Test that first,
  without the propeller.
- Keep the battery in a fireproof box, outdoors or near a door, with sand at
  hand. Do not charge it until it is cool.
- New propeller only. Throw it away if it touches anything.

## 1. Build the stand

```
   thrust cell     rear bearing     front bearing     motor plate
   [10 kg]<--ball--==[LM8UU]===========[LM8UU]==========|[motor]  propeller
                        |  8 mm shaft slides and turns
                        +-- 150 mm arm --> [1 kg cell]  torque
```

1. Fix two LM8UU linear bearings in line, 150 mm apart, on a plate bolted to a
   heavy bench. An 8 mm steel shaft runs through them. It can slide and turn.
2. Bolt the real motor plate to the front end of the shaft with a flanged hub.
   The shaft is pushed **away** from the propeller, onto the 10 kg cell, through
   a steel ball so that torque does not reach that cell.
3. Clamp a 150 mm arm on the shaft. Its tip rests on the 1 kg cell.
4. Put a clamp collar on the shaft so that it cannot slide out forwards.
5. Place the stand with 2 m of free air in front and behind.
6. Calibrate both cells on the finished stand: hang 0, 1, 2, 3 and 4 kg over a pulley
   for thrust, and 0 to 400 g at the arm for torque. Load up, then down. If up and down differ
   by more than 2 %, the bearings stick: align them.

Do not stay below 5000 rpm. The shaft with the drive on it can shake there.

Record thrust, torque, rpm, voltage and current at the battery side of the speed
controller, and three temperatures: motor can, motor plate, speed controller.

## 2. Bench checks, propeller off

| Step | Do | Expect | Put it in |
|---|---|---|---|
| 1 | Weigh motor, propeller, speed controller and battery. Measure the motor bolt circle and thread depth. | 165, 13, 30 and 720 g | `cots:` |
| 2 | Run the motor at full throttle for 5 s. Note rpm, volts and amps. | rpm near 1200 × volts, 3 A | `power.motor` |
| 3 | Hold one servo arm still at full command for 1 s. Note amps at 5 V. | 1.2 A, a guess | `power.ubec.I_servo` |
| 4 | Read the battery's cell resistances on the charger, at 20 to 25 °C. | 4 mΩ per cell, a guess | `power.battery.R_cell` |

Check the direction: seen from behind, the propeller turns clockwise, and it
blows backwards.

## 3. Thrust steps, no duct

**Cap the throttle at 89 % while the battery is full.** At full throttle a full
battery would push about 92 A through the motor, and the speed controller is
rated for 80 A. Set the same cap in the flight controller.

Start with a full battery. Go up through the numbered steps, then repeat going
down. Return to zero for 30 s after each step, and note the resting battery
voltage before the next one. Do the capped top step once.

<!-- predicted: scripts/thrust_stand.py, checked by tests/test_detail_models.py -->
| Step | Thrust N | rpm | Torque N·m | Battery V | Battery A | Power W | Hold s |
|---|---|---|---|---|---|---|---|
| 1 | 5.0 | 6517 | 0.08 | 24.3 | 3 | 80 | 10 |
| 2 | 10.0 | 9217 | 0.16 | 24.1 | 9 | 207 | 10 |
| 3 | 15.0 | 11288 | 0.23 | 23.9 | 16 | 374 | 10 |
| 4 | 20.0 | 13035 | 0.31 | 23.7 | 24 | 576 | 10 |
| 5 (hover) | 26.4 | 14987 | 0.41 | 23.3 | 38 | 883 | 10 |
| 6 | 30.0 | 15964 | 0.47 | 23.1 | 47 | 1074 | 5 |
| 7 | 35.0 | 17243 | 0.54 | 22.7 | 60 | 1367 | 5 |
| top, full battery, throttle capped | 39.5 | 18307 | 0.61 | 23.2 | 71 | 1651 | 5 |
| full throttle, landing charge | 38.5 | 18088 | 0.60 | 20.3 | 78 | 1590 | 5 |

Stop at once if:

- the motor can passes 90 °C, the motor plate 60 °C (the printed parts behind it
  soften near 70 °C), the speed controller 90 °C or the battery 60 °C,
- the battery current passes 78 A or the battery falls below 19.8 V,
- you hear a new noise, or the stand shakes.

Then discharge the battery until it rests at 3.75 V per cell, which is the state
at landing. Go up slowly to full throttle, watching the current, and hold for 5 s.

**Pass: at least 34.4 N at the landing charge.** That is 1.3 times the weight.

## 4. Same steps with the duct and the tail

Mount the whole duct with its stator tubes and vanes on the shaft, vanes at 0°.
Turn the propeller by hand first and check the gap all round. Calibrate again,
then repeat section 3.

Compare thrust at the same **power**, not the same rpm. The design counts no
gain from the duct. If the duct gives less thrust than the bare propeller, stop
and look for a rubbing tip or a blocked inlet.

## 5. Torque the vanes can cancel

Hold the hover thrust, 26.4 N. Move all four vanes together to 0°, 5°, 10°, 15° and
20°, first one way, then the other.

The stand now measures what is **left over**. The model says 0.41 N·m at 0° and
0.18 N·m at 20°. This is the open fault of the design: with 0.18 N·m left, the
aircraft turns in hover. If less than 0.05 N·m is left at 15°, the fault does
not exist and no change is needed. Otherwise the tail needs fixed blades or
larger vanes.

## 6. One mission

1. Full battery, duct on. Hover thrust for 80 s.
2. 15 minutes at about 161 W, the cruise power.
3. Hover thrust for 80 s again. Note the temperatures at the end.

| Pass if | Limit | Model |
|---|---|---|
| Hover power | at most 1014 W | 883 W |
| Charge left | at least 20 % | 26 % |
| Battery | at most 60 °C on a 40 °C day | 50 °C |
| Motor can and speed controller | at most 90 °C | not modelled |
| Motor plate | at most 60 °C | not modelled |

If the room is cooler than 40 °C, add the difference to every temperature before
you compare. Air in the stand is still; in cruise the aircraft cools better.

The 90 °C and 60 °C limits are estimates. Use the makers' limits if they are lower.

## 7. Put the results in the model

1. Save the **no-duct** steps of section 3 as a CSV file, thrust in N, torque in
   N·m, V0 the resting voltage before the step. The last row must be full
   throttle at the landing charge. Leave out the capped step.

   ```
   T,Q,rpm,V,I,V0
   5.0,0.08,6520,24.3,3.3,24.4
   ```

2. Run `python scripts/thrust_stand.py results.csv`. It prints the values for
   `config/detail_design.yaml` and the mission before and after.
3. If measured torque and torque from power differ by more than 10 %, do not use
   the results: check the KV, the current sensor and the torque cell.
4. Copy the values, set `I_servo` by hand, and rebuild as in the
   [tutorial](tutorial.md). Read the failed checks in [reference.md](reference.md).
