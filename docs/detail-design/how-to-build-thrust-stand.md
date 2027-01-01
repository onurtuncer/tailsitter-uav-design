# How to build the thrust stand

![Stand with the tail mounted](img/stand-overview.png)

The propeller pushes an 8 mm shaft onto one load cell. Its torque presses a
120 mm arm onto a second cell. A printed drum takes the place of the tailcone,
so the real motor plate, duct and vanes bolt on without change.

Parts, sizes and checks are in [reference-thrust-stand.md](reference-thrust-stand.md).
Drawings are in `out/stand/drawings.pdf`. Print files appear in `out/stand/stl/`
when you run `python scripts/build_thrust_stand.py`.

## Before you print

Measure these parts. Correct `rig:` in `config/detail_design.yaml` if they
differ, and build again.

| Part | Measure | Design value |
|---|---|---|
| Load cells | length, section, hole positions, which end has M5 | 80 x 12.7 x 12.7; holes at 5, 20, 60, 75; M4 free end, M5 fixed end |
| Shaft holder SHF8 | width, flange thickness, hole spacing | 43, 5, 32 |
| Linear bearing | outside diameter, length | 15, 24 |
| T-nut | fits the slot, thread | slot 8, M6 |

Torques: M3 in an insert 0.5, M5 in an insert 1.5, M5 with nut 2.5, M6 6, clamp
screw of the shaft holder 2 N·m.

## 1. Frame

1. Have the profile cut: one piece of 350 mm, two of 180 mm.
2. Drill the board for the four foot screws. Counterbore 24 mm wide and 10 mm
   deep from below, so that the nuts do not touch the bench.
3. Fix the posts to the board with four corner brackets, M6x20, a large washer
   and a nut below. Put one bracket ahead of each post and one behind, on
   opposite slots.
4. Slide six T-nuts into each top slot of the beam, two into the left side
   slot and two into the bottom slots at the posts.
5. Fix the beam to the posts with the other four brackets. Check that it is square.

## 2. Shaft and bearings

![Inside of the stand](img/stand-core.png)

1. Pull the rubber seals out of both linear bearings with a needle. They would
   hold back more force than the first thrust step can spare. Add one drop of light oil.
2. Set the M3 inserts in the bearing bases, flush.
3. Screw both bases loosely to the beam. Lay the bearings in with the shaft
   through both.
4. Push the shaft holder and the arm onto the shaft **between** the two bases
   before you fit the caps. Arm to the left, seen from behind.
5. Fit the caps. Tighten a little at a time. Stop when the bearing no longer
   turns in its seat. The shaft must slide under its own weight when you tip the stand.
6. Tighten the bases with the shaft in place. It lines them up.

## 3. Drum

1. Set the two M5 inserts in the small end and the four M3 inserts in the feet.
2. Screw the second shaft holder to the small end with two M5x16.
3. Push the drum onto the shaft until the shaft touches the bottom. Tighten the clamp.

## 4. Load cells

1. Fix each cell to its bracket with two M5x25 into the threads of the cell.
   Arrow on the cell: pointing the way the force pushes.
2. Put an M4x16 through the outer free hole of the 10 kg cell and a cap nut on
   the far side. The dome touches the middle of the shaft end.
3. Put an M4x20 through the end of the arm, head up, cap nut below. The dome
   rests between the two free holes of the 1 kg cell.
4. Fix both brackets to the beam.
5. Clamp the arm so that it is level and 5 mm ahead of the bearing base next to the drum.
   Measure 120.0 mm from the shaft to the dome. Write down what you get: it is
   the lever of every torque reading.

## 5. Motor, then duct

![Order of the parts on the shaft](img/stand-exploded.png)

1. Cut the motor shaft and fit the propeller adapter as in
   [how to assemble](how-to-assemble.md#4-tailcone). Screw the motor to the
   motor plate with four M3x8 from the front.
2. Screw the plate to the four feet of the drum with M3x10. Lead the motor wires
   out between the feet.
3. Fix the speed controller on its cold plate to the board, not to the drum.
   Leave a soft loop of at least 150 mm in every wire that goes to the drum:
   a stiff wire shows up as torque.
4. For the duct test, push the two strut rods through the duct and the drum,
   and finish the tail as in [How to assemble](how-to-assemble.md). Leave the
   legs off.

## 6. Clamp and calibrate

1. Clamp the board to a heavy bench with two clamps at its front edge. The duct
   must hang past the edge of the bench, with 2 m free in front and behind.
2. Thrust: before the motor is on, unclamp the stand and hold it upright,
   thrust cell at the bottom. Put 0, 1, 2, 3 and 4 kg on the drum, up and
   then down.
3. Back on the bench, tie a cord to each side of the drum, lead both forward
   over a smooth bar and hang 2 kg. The reading must agree within 2 %. If not,
   the bearings stick: loosen the caps and line them up again.
4. Torque: hang 0, 100, 200, 300, 400 and 500 g on the head of the arm screw. 100 g is
   0.118 N·m.
5. Repeat step 4 with the duct and all wires on. Tap the board before each
   reading. Up and down may differ by 0.02 N·m at most.

Then go to [How to test the drive](how-to-test-thrust.md).
