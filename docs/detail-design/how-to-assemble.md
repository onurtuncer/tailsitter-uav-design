# How to assemble the airframe

Torques are in the joint table of [reference.md](reference.md#bolted-joints).
Part numbers are on the drawings. **Keep the propeller off until step 7, and
the battery disconnected whenever the propeller is fitted.**

## Before you start

1. [Test the drive on a thrust stand](how-to-test-thrust.md). Stop if thrust at
   the landing charge is below 1.3 times the all-up weight.
2. Correct `power:` in `config/detail_design.yaml` with the results.
3. Measure the servo shaft position and the motor thread depth. An M3x8
   through the 2 mm plate enters the motor 5.5 mm and must not touch the
   windings.
4. Print a coupon in each material and pull one insert of each size.
5. Ream every tube bore until the tube slides by hand.

![Interior with the lid off](img/interior.png)

## 1. Frame

1. Bond seven M3 nut blocks inside each longeron: two behind the top face for
   the lid, five behind the outer face for the shell. Roughen the block, coat
   it with epoxy and slide it in on a rod. Pull it against the wall with a
   greased screw until the glue is hard. Do this before any other screw goes
   through the tube.
2. Bolt the four crossbeams under the longerons (J03).
3. Bolt the spar saddles (J13) and pin saddles (J14) under the longerons.
   Leave them loose, pass the spar and pin through, then tighten.
4. Remove the spar and pin.

## 2. Trays

1. Hang the battery cradle under the longerons with eight M3x16 from above
   (J11). The high stop faces the nose. Thread both straps through the slots
   in its floor.
2. Fit four isolators on crossbeams 1 and 2 (J09). Screw the GPS bridge to
   the tray from below (J10), then the tray to the isolators.
3. Tape the flight controller and GPS in place. Tape the radio, power module,
   servo regulator, airspeed sensor and receiver to the underside of the
   cradle. Set the regulator to 5 V before connecting any servo.

## 3. Lower shell

1. Bond the forward and aft shells at the lap joint, on the frame, so they
   cure straight. Do the same with the lid.
   Fit the pitot mast to the belly (J28) and glue the tube in it. Put a
   grommet in the hose hole.
2. Fit the ESC cold plate (J07). Fix the ESC to it with the thermal pad.
   Screw the arming socket to the belly from inside (J38). Wire it into the
   positive battery lead.
3. Drop the frame into the shell.
4. Fit the side screws J01.
5. Measure the dome. Bond it to the nose ring with neutral-cure clear
   silicone; super glue fogs it. Let it cure for a day.
6. Build the camera unit:
   - Measure the camera board and the servo before printing the parts.
   - Bond the lever into the cradle. With the camera forward it points up and aft.
   - Screw the camera board to the cradle (J30), the servo under its strap (J32)
     and the computer on its spacers (J33).
   - Hang the cradle between the arms (J31), with the 2 mm spacer on the lever
     side. Put low-strength threadlocker on these two screws and do not clamp:
     the cradle must swing freely.
   - Set the servo to mid travel, then fit its arm pointing straight up with
     the camera at 45 deg. Drop in the rod and clip both keepers on.
   - Leave a loose loop in the camera cable, on the side away from the lever.
   - Screw the unit into the nose ring from behind (J29).
7. Slide the ring into the lower shell and fit its three screws (J27).

## 4. Tailcone

1. Set four inserts in the motor ring and one in the lid boss.
2. Slide the tongues inside the longerons and fit J04.
3. Mark the motor shaft 7 mm from the fixed end. Cover the bearing and the
   windings with tape, then cut the shaft there with a thin grinding disc.
   Clean off every chip: the magnets hold steel dust.
4. Bolt the propeller adapter to the spinning end with its own screws and
   medium threadlocker.
5. Screw the fixed end of the motor to its plate (J15) with medium threadlocker.
   Check that no screw touches a winding.
6. Feed the leads forward and screw the plate to the ring from aft (J16).

## 5. Duct

1. Hold the duct over the tailcone.
2. Push each strut rod in from outside: block, tailcone, far block. Centre
   it to 0.5 mm.
3. Check that the duct bore runs true to the motor axis within 0.5 mm, then
   tighten the clamps (J17).

## 6. Vane cartridge, on the bench

1. Measure one servo first: case height, shaft offset from the case end, shaft
   diameter and any fixed mounting tabs. Correct `cots: servo` in
   `config/detail_design.yaml` and rebuild before printing. Then set eight M2
   inserts in the cartridge ears.
2. Ream each pair of bearing seats in line. Press in eight 684ZZ bearings
   from the gap between the webs, inner one first, with retaining compound
   on the outer ring only.
3. Line the two long sides of each servo pocket with 0.13 mm double-sided
   tape. Drop the servo in from outside. Fit the strap (J22).
4. Slide a lever in sideways between the two stop columns, arm outward, until
   it sits between its bearings. Push the shaft in from outside.
   Check 0.05 to 0.10 mm end play, or face the lever bosses. Leave the lever
   set screw loose.
5. Lay one printed clamp half under the shaft end, flat to flat. Add the vane
   and the second half. Fit four M2x12 with nyloc nuts (J23, 0.05 N·m, just
   snug). The flats carry the load, so do not overtighten. Use no
   threadlocker here: it can crack PETG.
6. Power the servos to neutral. Press each servo arm on square to the rod and
   fit its centre screw from outside. Do this before the rod goes on.
7. Bend the rod: two 90° ends, 18.9 mm apart, legs 4.4 mm from the wire
   centre. Drop it straight into the servo arm and the lever. Snap a keeper on
   each leg from the open side. No tool is needed.
8. Set neutral. Servo at neutral, vane held at 0° with a straightedge along
   the cartridge, lock the lever set screw (J26, 0.6 N·m, medium
   threadlocker). Use a plain 1.5 mm hex key: it passes under the rod, a
   driver with a 4 mm shank does not.
9. Drive ±20°. Then push each lever by hand: it must meet its column near 25°
   on both sides. If the two sides differ by more than 2°, bend a new rod.

Do steps 6 to 9 on the bench. The housing covers the servo arm screw and the
lever set screw once the cartridge is in.

## 7. Propeller and centerbody

1. Open the propeller bore to 6 mm with a reamer, on a drill press. Check the
   balance. Fit the propeller with its lettered face forward, toward the motor. Add
   the washer and a **new** M6 nyloc nut, not the spinner nut. Tighten to 2.5 N·m.
2. Turn it by hand. Every tip must clear the duct by 2 mm or more.
3. Set four M3 inserts in the centerbody from aft and four M2 inserts from the
   forward face, 1.5 and 11.7 mm deep. Slide it into the duct,
   closed end leading, and push the four short stator tubes in from
   outside until they are flush with the sockets.
4. Fit J20 from aft, between the four cartridge bosses, then J19 at the four outer
   ends.
5. A standard servo plug is about as wide as the 8 mm tube bore. Lead bare wires, one servo per
   tube, past the cross screws to the outer tube end and along the blocks. The
   struts are solid: tape the wires flat along the aft side of each strut and lead
   them in through a cooling slot of the tailcone. Keep them clear of the
   propeller. Sleeve them at the tube mouth and at the slot. Crimp a
   micro plug on each hub end and on each servo lead.
6. Join the four plugs. Slide the cartridge in from aft, shafts in their slots,
   and tuck the plugs into its centre hole. Fit the tail
   fairing over it with the four J21 screws, which hold both.

To service a vane or servo, undo J21, pull the cartridge out and part the four plugs.

## 8. Legs

Push each leg fully into its socket, drill through the block with a sharp
3 mm bit and fit J18. Add the rubber feet.

## 9. Wing

![Right wing, exploded, with the step numbers below](img/wing-exploded.png)

Print each panel standing on its joint face with an 8 mm brim. The only
support is in the open servo pocket. Remove it from below.

1. Push the spar through both panels dry. It should slide by hand and grip
   lightly at the root and the far end. Ream only those two 15 mm ends.
2. Bond the inner and outer panels on the spar and joint rod. Protect the
   spar with release film so it still slides. Keep glue out of the wire slot.
   Set the M3 insert in the tab of the root plate. Push the spar and the rear
   pin through the plate into the wing and glue the plate between the skins,
   tab square to the spar. Take the spar and the pin out before the glue is
   hard.
3. Tape the aileron extension lead to a 1.5 mm rod and push it from the servo
   pocket through the slot until it leaves the wing root. Leave
   150 mm at the root and tape the servo plug to it in the pocket.
4. Line the aileron slot. Fold the 0.2 mm brass strip to a U, grease the bent
   end of the drive shaft and use it as a spacer. Push the liner in from the
   nose with a little thin epoxy, and keep glue off the shaft. Then push the
   hinge pin through the aileron and the hinge beam on the bench. The aileron
   must drop freely both ways; sand the nose if it rubs in its seat. Slide the
   drive shaft through the beam, then glue the beam between the skins, flush
   above and below. Leave the shaft and the pin in until the glue is hard,
   then take all three out.
5. Glue the tip cap on, rim inside. Do not glue near the hinge pin.
6. Prepare the servo on the bench. Centre it with the receiver or a tester,
   then fit its arm square to the case and tighten the arm screw. Set the arm
   in the slot of the coupler and fit two M2x8 (J35, 0.02 N·m). They cut
   their own thread in the arm. Join the plugs, tuck the lead behind the case
   and lower the servo into its pocket.
7. Push the shaft in from behind until it stops in the coupler, bend toward
   the wing tip and level. Snug the set screw (J36) on the flat. Slide the
   aileron over the bend, push the hinge pin in from the tip and close the
   hole with the M2.5x3 set screw. Hold the aileron level and tighten J36 to
   0.05 N·m. Drive it to ±20° and feel for rubbing. Grease the bend, never
   glue it: it slides about 1 mm in the slot.
8. Fit the servo cover with four M2x6 (J24, finger-tight with threadlocker).
9. Pass the spar and pin through the fuselage. Put each aileron plug in
   through the tab opening first. Lay its flat lead round the end of the
   third crossbeam and in underneath it. Then slide both halves on until the
   tabs sit under the longerons, and check that no lead is pinched.
10. Take the lid off and fit one M3x16 per side from above, through the
    longeron into the insert of the tab (J12, 0.25 N·m, threadlocker). This is
    the only screw to undo when you take a wing off.

To change a servo, take off the cover, the hinge pin and the aileron. Loosen
J36, pull the shaft out to the rear and lift the servo out.

## 10. Battery, lid and balance

1. Take the arming plug out. Seat the battery against the aft stop, pull both
   straps tight and connect it.
2. Lower the lid straight on. Fit four screws in the longerons, one aft
   (J06) and one in the nose ring (J27).
3. Weigh the aircraft and find the CG. It must lie within 5 mm of the
   station in the reference. The battery
   cannot move, so tape a small weight at the end that is too light.
4. Fit the arming plug only when the aircraft stands ready and everyone is
   clear of the propeller. Pull it before touching the aircraft again.

## 11. Ground checks

1. Tap the centerbody and the duct with a phone or accelerometer attached.
   Both must ring above 330 Hz.
2. Drop the aircraft 50 mm onto its legs with dummy masses. That is a 1 m/s
   touchdown. Look for white marks at the blocks and tailcone.
3. Hang 1.5 times the limit load on each wing with sandbags.
4. Run up tethered, then retorque J15, J16 and J17.
