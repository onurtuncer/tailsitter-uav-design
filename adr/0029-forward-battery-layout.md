# 29. Battery behind the nose, no payload bay

Status: Proposed (amends ADR-0020, ADR-0026, ADR-0027, ADR-0028)

## Context

The chosen camera unit weighs about 65 g, but the layout was balanced for a
500 g payload. The other 445 g had to stay as dead mass, because without it
the centre of gravity moved 41 mm aft. The wing could not follow: the tailcone
and the duct were in the way.

## Decision

1. The battery sits right behind the camera computer, 79.5 mm further forward.
   The flight controller and GPS sit behind it, the speed controller below.
2. The payload bulkhead, plate, rubber mounts and keyholes are removed. The
   crossbeams, longerons and nose ring hold the shell shape.
3. The cylinder is 39 mm longer (hull 599 mm). Wing, tail and legs move aft
   together, so the distance from wing to vanes does not change.
4. The print seam moves to station 240. All fuselage parts still fit the bed.
5. The frame has five crossbeams. The second one carries both the battery tray
   and the front of the flight-controller tray.
6. The shell screws go into rivet nuts in the outer wall of the longerons. The
   old through-screws ended against the side of the battery.

## Consequences

- Mass falls from 2.74 to 2.28 kg and thrust-to-weight rises from 1.06 to 1.27.
  The target is still 1.3.
- The aircraft no longer carries a 0.5 kg payload. `config/mission.yaml` still
  says it does, so the sizing notebooks describe a heavier aircraft.
- A heavier camera needs a new balance.
- The hull is longer and has about 4 % more skin area. Drag and stability have
  not been recomputed.
- The battery has no fore-and-aft adjustment. Trim with a small weight.
