# Architecture Decision Records

This folder holds Architecture Decision Records (ADRs) — short documents
capturing an architecturally significant decision, its context, and its
consequences. New ADRs are added when an architectural decision is made;
existing ADRs are never rewritten (a superseding decision gets a new ADR
that marks the old one `Superseded`).

Format: one file per decision, `NNNN-kebab-title.md`, each with
**Status / Context / Decision / Consequences**.

| ADR | Title | Status |
|-----|-------|--------|
| [0001](0001-one-way-design-pipeline.md) | One-way design pipeline (config → src → notebooks → out → cfd) | Accepted |
| [0002](0002-all-physics-in-src-no-magic-numbers.md) | All physics in `src/`; no magic numbers in Python | Accepted |
| [0003](0003-cots-edf-derived-disk-loading.md) | COTS 195 mm EDF; disk loading derived, not configured | Accepted |
| [0004](0004-dual-roll-control-vanes-and-ailerons.md) | Dual roll control: jet vanes (hover) + ailerons (cruise) | Accepted |
| [0005](0005-mass-fraction-carve-out-with-traceability.md) | Mass-fraction carve-out with traceability and a guard | Accepted |
| [0006](0006-tag-driven-versioning-and-ci-tiers.md) | Tag-driven versioning and tiered CI | Accepted |
| [0007](0007-vibration-isolation.md) | Soft-mount the FC/IMU and payload against EDF imbalance | Accepted |
| [0008](0008-segmented-fdm-construction.md) | Segmented-FDM construction as the baseline airframe | Amended by 0010 |
| [0009](0009-thermal-paths-as-structure.md) | Thermal paths as structure (ESC cold-plate + vented battery bay) | Accepted |
| [0010](0010-semi-monocoque-clamshell.md) | Semi-monocoque clamshell fuselage (external review) | Accepted |
| [0011](0011-px4-flight-validation-before-custom-fc.md) | Fly on PX4 + COTS Pixhawk before a custom flight controller | Accepted |
| [0012](0012-post-freeze-as-selected-resolve.md) | Post-freeze as-selected re-solve as new downstream notebooks | Accepted |
| [0013](0013-thin-notebooks-code-in-src.md) | Thin notebooks: physics/plots/reports code lives in src | Accepted |
| [0014](0014-battery-pack-transient-thermal-check.md) | Battery pack mission-transient thermal check | Accepted |
| [0015](0015-naca-4412-airfoil-reselection.md) | Airfoil re-selection: NACA 2412 → NACA 4412 | Accepted |
| [0016](0016-aeolion-geometry-handoff.md) | Versioned JSON plus STEP for the Aeolion handoff | Accepted |
| [0017](0017-prop-blade-clark-y-section-and-rotation-sense.md) | Propeller blade section (Clark Y) and rotation sense | Accepted |
| [0018](0018-aeolion-handoff-own-notebook.md) | Aeolion handoff as its own pipeline notebook stage | Accepted |
| [0019](0019-body-drag-area-and-wing-comparison.md) | Fixed body drag area in NB2 + candidate-wing comparison | Accepted |
| [0020](0020-detail-design-tail-load-path.md) | Detail design: the vane group hangs on the duct | Proposed |
| [0021](0021-detail-strength-criteria.md) | Strength criteria for the detail design | Proposed |
| [0022](0022-motor-and-propeller-match.md) | The frozen motor cannot hover the vehicle | Proposed |
| [0023](0023-larger-vanes-and-drive-cartridge.md) | Larger vanes, vane drives in a removable cartridge | Proposed |
| [0024](0024-servos-sold-in-turkey.md) | Servos sold in Turkey: EMAX ES3352, on four short stator tubes | Proposed |
| [0025](0025-duct-encloses-the-vanes.md) | Duct encloses the vanes | Proposed |
| [0026](0026-printed-vane-clamp.md) | Printed vane clamp and payload plate | Proposed |
| [0027](0027-clear-nose-and-printable-fuselage.md) | Clear nose, serviceable and printable fuselage | Proposed |
| [0028](0028-servo-tilted-nose-camera.md) | Servo-tilted nose camera | Proposed |
| [0029](0029-forward-battery-layout.md) | Battery behind the nose, no payload bay | Proposed |
| [0030](0030-printable-wing-panels.md) | Wing panels with leaning ribs and a wire slot | Proposed |
| [0031](0031-geodetic-wing-ribs.md) | Geodetic wing ribs | Proposed |
| [0032](0032-hidden-aileron-drive.md) | Aileron drive inside the wing | Proposed |
| [0033](0033-closed-aileron-hinge.md) | Closed aileron hinge and lined slot | Proposed |
| [0034](0034-wing-root-plate.md) | Wing root plate with retention tab | Proposed |
| [0035](0035-power-chain-solved-together.md) | Battery, motor and propeller chosen together | Proposed |
| [0036](0036-reflex-wing-and-incidence.md) | Reflex wing section, set 4 degrees nose up | Proposed |
