# 24. Servos sold in Turkey: EMAX ES3352, on four short stator tubes

Status: Proposed (amends ADR-0020 and ADR-0023)

## Context

The parts must be bought in Turkey. A search on 2026-12-30 found no Turkish
shop with the KST X08 in stock. Of the metal-gear servos sold there:

| Servo | Size, mm | Torque at 4.8 V | Verdict |
|---|---|---|---|
| EMAX ES3352 | 23.2 x 9.2 x 24.05 | 2.4 kg·cm | Slim enough, four times the need |
| EMAX ES08MD II | 23 x 11.5 x 24 | 1.5 kg·cm | Strong enough, but wider |
| EMAX ES9052MD | 19.9 x 8.8 x 23.1 | about 0.5 kg·cm | Too weak for the vanes |

The ES3352 is taller than the X08. In the tail its case reaches almost to the
axis, where the two through-tubes crossed.

## Decision

1. All six servos are EMAX ES3352, the 4.8 to 6 V version, not the HV one.
2. Four short stator tubes replace the two through-tubes. Each is pinned in
   the duct (J19) and in the centerbody (J20). Nothing crosses the hub.
3. Each tube carries the wires of one servo.
4. The wing pocket grows 7 mm inboard. The aileron linkage does not move.
5. Shops quote 24.05 mm height without saying whether it includes the shaft.
   The model uses it as case height, so the servo fits either way.

## Consequences

- Six servos weigh 21 g more; the shorter tubes give some of it back.
- The side holes for wires in the old tubes are gone.
- **Measure one servo before printing.** Shaft offset (5.5 mm assumed), shaft
  diameter, case height and any fixed mounting tabs are not published. Fixed
  tabs would not fit the cradle and would have to be cut off.
- The conceptual component catalogue still selects the KST X08.
