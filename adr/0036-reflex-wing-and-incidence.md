# 36. Reflex wing section, set 4 degrees nose up

Status: Proposed (amends ADR-0015 for the detail design)

## Context

ADR-0015 asked for a trim check of the NACA 4412 wing. It was never added. The
section pitches the nose down with about 0.95 N·m at 20 m/s. The vanes are the
only pitch control and can hold about 0.33 N·m, so the aircraft could not have
held level flight.

## Options

- **Elevons on the 4412.** They would work, but deflect up all the time, cost
  lift, and need two larger drives.
- **CG further aft.** Trim would need a statically unstable aircraft.
- **Reflex section alone.** The wing then balances, but the hull flies 6° nose
  up. The duct lifts at the tail and pushes the nose down again, 0.35 N·m.
- **Reflex section and incidence.** With the wing 4° nose up on the hull, the
  duct is nearly unloaded.

## Decision

1. Section NACA 33112: reflex camber, 12 % thick, so spar, servo and ribs stay.
2. Incidence 4°, turned about the spar.
3. Span and chord stay. Stall rises to 13.6 m/s, 1.47 times below cruise.
4. `detail/trim.py` computes trim with a vortex lattice of wing and duct. Trim
   may use half of the vane moment.

## Consequences

- About 0.11 N·m is left for the vanes, less than a third of what they have.
- The static margin is about 10 % of chord.
- Maximum lift of 1.38 comes from NeuralFoil, a trained model. Profile drag is
  higher than for the 4412 by about 0.004. Check both with XFOIL or a tunnel.
- Propeller inflow and legs are left out of the trim model. Check pitch trim in
  CFD before building the wing.
- The conceptual study and its CFD cases still use the 4412.
