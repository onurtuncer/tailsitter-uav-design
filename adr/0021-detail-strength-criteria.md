# 21. Strength criteria for the detail design

Status: Proposed

## Context

The study had no stress analysis. Printed plastic, thin aluminium tube and
carbon tube need one set of loads, factors and allowables.

## Decision

- Limit loads: 2.5 g manoeuvre, 1.0 m/s touchdown on two diagonal legs,
  maximum thrust with stalled vanes, 10 g equipment retention, 35 m/s.
- Ultimate factor 1.5, with a further 1.15 on every joint.
- Printed PETG is allowed 16 MPa across layers and 30 MPa in plane.
  Foamed ASA is allowed 4 and 8 MPa.
- Tightening torque is the lowest of the screw, insert and head-bearing
  limits. Head pressure on PETG is capped at 20 MPa because it creeps.
- Holes, joint checks and BOM are all generated from one fastener list.
- Aluminium screws only where the joint is not in the thrust, wing or
  landing load path.

## Consequences

- Allowables for printed parts, inserts and rubber bobbins are estimates.
  They need coupon tests before flight.
- The methods are hand calculations. No finite element or fatigue analysis
  has been run.
