# Why the airframe is built this way

![Exploded view](img/exploded.png)

## Follow the load

At touchdown the legs push on four blocks moulded into the duct. Each block
hands the load to a carbon tube that runs through the tailcone to the block
on the far side. The tube is continuous, so the bending from opposite legs
balances inside it, and the printed tailcone only sees bearing load. The
tailcone passes the load to two aluminium longerons, and the battery,
electronics and wing all hang on those.

The wing works the same way. A 1 m carbon tube runs through the fuselage
under the longerons and carries bending. A thin pin further aft stops the
wing rotating. One screw per side stops it sliding off.

## Why the ribs cross

![Right wing from below, lower skin removed](img/wing-inside.png)

Each wing panel prints standing on its joint face. A flat rib would then be a
ceiling with nothing under it. These ribs run diagonally in two directions,
so they climb at 45° and every layer rests on the one below. This is the
geodetic layout. It also holds the thin skin on small diamonds with 35 mm
sides, which wrinkle later than long strips do
([ADR-0031](../../adr/0031-geodetic-wing-ribs.md) has the comparison).

The spar alone is sized for the full load. If the skin wrinkles, the wing
loses shape, not strength. A hard plastic plate closes the root and
carries the retention tab ([ADR-0034](../../adr/0034-wing-root-plate.md)). A straight slot through all ribs takes the servo lead to the fuselage.
The tip would be a ceiling, so it is a separate cap.

The spar bore is loose except for 15 mm at each end. The ends hold the wing
in place, and the long middle cannot jam
([ADR-0030](../../adr/0030-printable-wing-panels.md)).

## Why the duct carries the vanes

![Section through the tail](img/tail-section.png)

The vanes sit behind the propeller, so no fixed structure can reach them
from the fuselage. The duct is the only stationary path around the blades.
Four short stator tubes hold the centerbody. They stop at the sockets, because
the servos fill the hub, and each carries the wires of one servo.

## How the control surfaces turn

![Vane module, cut open](img/vane-module-cut.png)

### The vanes are not enough yet

The propeller leaves the air spinning, and an equal torque tries to spin the
aircraft. Only the four vanes can oppose it. At full travel they hold about
half of it, so the hover check fails and nothing is left for steering. The
design keeps this as an open finding (ADR-0023).

### One cartridge

![Vane module exploded along its axis](img/vane-module-exploded.png)

All four drives sit on one spider. Take off the tail fairing with its four
screws and the whole set slides out aft, wires last. The stator tubes stay in
place because the four arms pass between them.

### One drive

![One vane drive pulled apart along its shaft](img/vane-drive.png)

The shaft runs in two 684ZZ bearings 13.5 mm apart. The lever hub fills the
space between them and touches only their inner rings, so one set screw both
drives the shaft and keeps it from sliding. The servo turns it through a
parallelogram, so its own bearing carries no air load. Two printed columns
catch the lever if the servo runs away.

### The aileron drive

![Aileron drive in place, seen from below](img/aileron-drive.png)

The servo lies in the thick part of the wing and turns a steel shaft that runs
back to the hinge. The last 7 mm of the shaft are bent by 30° and sit in a flat
slot in the aileron. The bend is exactly on the hinge axis. When the shaft
turns, the bent end swings up or down and takes the aileron with it. Nothing
sticks out of the wing.

![Three positions of the aileron](img/aileron-motion.png)

The shaft turns 39° for 20° of aileron. That halves the effect of play in the
servo gears. The slot is lined with brass, so the steel does not wear the plastic. The
liner is flat, not a tube, because the bent end also swings about 6° sideways
in the slot. It must never be glued in.

![Closed hinge, and cuts at three angles](img/aileron-hinge.png)

One steel pin runs through three lugs on the wing and the nose of the aileron.
The aileron nose is round, runs the full length and is centred on the pin. It
turns in a hollow seat in the hinge beam, whose lips are flush with the wing.
The gap stays 0.4 mm at every angle, and the shaft cannot be seen. The build script drives every surface through its travel and fails
on any contact ([ADR-0032](../../adr/0032-hidden-aileron-drive.md)).

## What sizes what

| Part | Sized by |
|---|---|
| Strut rods, 10 mm solid | Staying above shaft speed, and bending at touchdown |
| Stator tubes, 10 x 8 | Staying above shaft speed, not strength |
| Wing spar length | Skin buckling outboard of a shorter spar |
| Leg splay | Tipping in wind on the ground |
| Screw torque | Pressure under the head on plastic, not the screw |

## Why the battery, motor and propeller belong together

A battery gives its lowest voltage at landing, which is when the aircraft
needs thrust most. The design therefore solves pack, motor and propeller
together, minute by minute, and applies the thrust target at landing.

The flatter 8x4.5 propeller needs about a fifth less power than an 8x6 for the
same thrust. The larger motor wastes less voltage and has more metal to soak up
heat. A LiPo pack is heavier than lithium-ion cells but sags much less.
[ADR-0035](../../adr/0035-power-chain-solved-together.md) compares the options.

The motor is the strongest one in stock in Turkey. It is made for four cells and
runs on six, so the throttle is capped to keep its speed within the maker's
limit ([ADR-0039](../../adr/0039-sunnysky-x2826-motor.md)).

## Why the wing points up and its tail curls up

An ordinary wing section pitches the nose down. Most aircraft hold that with a
tailplane. This one has only the vanes, and in cruise the jet on them is weak.
A reflex section curls up at the trailing edge and balances itself.

The duct matters too. It is a ring-shaped wing behind the CG, so when the hull
flies nose up it lifts the tail. The wing is therefore set 4° nose up on the
hull, and the hull and duct fly nearly level.
[ADR-0036](../../adr/0036-reflex-wing-and-incidence.md) has the numbers.

## What the vanes still cannot do

- **Roll in hover.** They hold about half of the propeller reaction (ADR-0023).
- **Crosswind in hover.** They hold 2 to 3 m/s against a target of 5 m/s.

Both checks, and the motor heat check below, fail on purpose in the [reference](reference.md#checks), until a
test or a design change settles them.

## What is not proven

- Strength of printed parts, inserts and rubber bobbins is estimated.
- The servo's shaft position and the motor's thread depth are not published.
  Measure them on the received parts.
- Landing load comes from a linear spring model of the tubes.
- Flutter and fatigue have not been analysed.
- The motor may get too hot. The maker vouches for about 41 s at the hover
  current; a climb with transition takes 80 s. This check fails until the
  thrust stand shows the temperature.
- The motor's hole pattern and its propeller adapter are not published.
  Measure them before you drill the plate or print the duct.
- Trim leaves out the propeller inflow and the legs. Maximum lift of the wing
  section comes from a trained model, not a test.
- Pack resistance, servo stall current and cruise drag are estimates. The
  [thrust-stand test](how-to-test-thrust.md) replaces the first two.
- Full throttle on a full battery would overspeed the motor and draw about
  83 A through an 80 A speed controller. The flight controller must cap the
  throttle at 88 % there.
- The speed controller does not report rpm or current. Current comes from the
  power module.
- The ESC cold plate keeps the shortfall reported in ADR-0009. Its area here
  is 36 cm² against the 246 cm² that model asks for. Measure the ESC loss on
  the thrust stand before closing the skin.

## Nose and fuselage

![Fuselage cut open](img/fuselage-cut.png)

The nose tip is a stock clear hemisphere, so one tilting camera sees forward
and down. The hull radius is 40 mm where the 80 mm dome starts, which keeps
the nose length. Without a closed tip the shells also print upright without
support. The reasons for the other changes are in
[ADR-0027](../../adr/0027-clear-nose-and-printable-fuselage.md).

## Why the battery sits behind the nose

The camera is light, so the battery balances the tail. It sits as far forward
as the camera computer allows, and the hull was made 39 mm longer for it
([ADR-0029](../../adr/0029-forward-battery-layout.md)).

It hangs between the longerons, not on top of beams. An 827 g pack that sits
high would pull the CG off the thrust line, and the vanes would spend travel
in hover just to hold the nose straight. The cradle also ties the longerons
together at the front, and the small electronics tape to its underside.

## Nose camera

![Camera at 0, 45 and 90 degrees](img/camera-tilt.png)

One small camera is turned by a servo instead of a ready-made gimbal, because
no gimbal camera that fits the dome was found in Turkish shops. The servo sits
behind the camera, since there is no room beside it in the dome. Equal arms
make the camera turn by the same angle as the servo.
[ADR-0028](../../adr/0028-servo-tilted-nose-camera.md) gives the limits.

## Which small parts are printed, and which stay metal

The vane clamp sees about 2.4 N, so strength does not pick its material. Creep
does: plastic slowly relaxes under a tight screw. The clamp is therefore two
printed halves that lock on flats of the shaft. It holds even if its screws
relax. PETG is enough and is already used for the rest of the tail.

| Part | Material | Why |
|---|---|---|
| Vane clamp | PETG print | Low load, shape-locked on the shaft |
| Payload plate | PETG print, two ribs | Low load; the ribs keep it stiffer than the rubber isolators |
| Vane lever | Aluminium | One set screw holds the vane angle by friction, and the pushrod hole must not wear |
| Motor plate | Aluminium | Carries full thrust and sits against the hot motor |
| ESC cold plate | Aluminium | Conducts heat |

Carbon-filled nylon (PA-CF) is a drop-in upgrade for the clamp: set
`vane_root_mat: PA-CF`. It is stiffer when dry and takes more heat, but it
loses about a third to a half of its stiffness and strength in moist air, and
it needs a hardened nozzle and a dried spool.
