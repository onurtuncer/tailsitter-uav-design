# 26. Printed vane clamp and payload plate

Status: Proposed (amends ADR-0023)

## Context

The vane root clamp was CNC aluminium with two set screws on the shaft. The
team prints most of the airframe and wants to print this part too. A set screw
cannot be relied on in plastic, because the plastic creeps and the screw goes
slack.

## Decision

1. The clamp is two printed halves that split on the vane mid-plane. Each is
   printed flat on its split face without support.
2. The shaft has two flats 0.6 mm deep and 4 mm long. The halves close on
   them, so torque and axial pull go through shape. Four M2x12 only keep the
   halves shut. The two M3 set screws per vane are gone.
3. The material is PETG, as in the rest of the tail. PA-CF is allowed.
4. The payload interface plate is a printed PETG ring, 2 mm thick with two ribs
   2.8 mm high on the isolator side. Its outline and isolator holes stay.
5. The vane lever, motor plate and ESC cold plate stay aluminium.

## Consequences

- One clamp weighs 2.1 g instead of 5.1 g.
- The payload plate weighs about 11 g instead of 20.6 g. A plain ring of equal
  stiffness would save only half as much.
- The payload is not chosen yet, so the plate has a universal M3 pattern: a
  30.5 mm square, and slots for 25 mm by 39 to 60 mm, level or upright. A
  payload with another pattern needs its own printed plate.
- The clamp must hold with loose screws; a design check covers that.
- No threadlocker on the clamp screws. It can crack PETG.
- PETG softens near 70 °C. Do not leave the vehicle in a hot car.
- Pull-test one printed clamp on a shaft before flight.
