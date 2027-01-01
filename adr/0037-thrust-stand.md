# 37. Thrust stand that carries the real tail

Status: Proposed

## Context

The power model rests on a bench table of another motor and on estimated
resistances. The vanes may not cancel the propeller torque in hover. Both
questions need thrust and torque at the same time, with and without the duct
(ADR-0023, ADR-0035).

## Options

- **Buy a stand.** Thrust and torque stands for this size are imports and do not
  hold our duct.
- **Hinged arm on one cell.** Simple, but it measures thrust only.
- **Shaft that slides and turns in linear bearings, two cells.** Chosen.

## Decision

1. The shaft runs in two LM8UU bearings. It pushes a 10 kg cell with thrust
   and, through a 120 mm arm, a 1 kg cell with torque. Domed nuts make both contacts.
2. A printed drum with the bolt circle and strut bores of the tailcone holds the
   aircraft's own motor plate, duct and vanes.
3. The shaft is 8 mm, not 12 mm. The thin shaft puts its shaking speeds below the
   speeds we measure at. A 12 mm shaft would put one at the first step.
4. The beam is an aluminium profile 30 x 60. It stays close to the outline of the hull,
   so the air reaches the duct much as it does in flight.
5. The model, checks and drawings come from `detail/stand_cad.py`,
   `detail/stand_calcs.py` and `scripts/build_thrust_stand.py`.

## Consequences

- With the duct on, nothing may be held below 9000 rpm, so the 5 N step is left
  out. Without it the limit is 5000 rpm.
- Linear bearings are not made to turn. They may hide up to about 0.01 N·m. That is
  a small part of the 0.18 N·m in question, and calibration shows it.
- Load cell, shaft holder and bracket sizes are common values, not from a data
  sheet. Measure them before printing.
- Not analysed: gyroscopic effect of the propeller and shaking of the
  cells themselves. Average each reading over at least 3 s.
