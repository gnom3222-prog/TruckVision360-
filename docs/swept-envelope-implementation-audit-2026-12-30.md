# Swept-envelope implementation audit — 2026-12-30

Status: implementation inventory and validation boundary only. This document does not approve the planner for operational manoeuvring.

## Audited source

The audit was rechecked against main commit `3c9fac0dec7f2005c032fd6b646bcb0ef0cd1385` and the current `vehicle-physics.js` / `articulated-planner.js` source. The intervening mainline change adds a regression test that explicitly keeps the equivalent-single-axle model outside safety-grade eligibility; it does not change the collision geometry or planner equations.

## What the current collision geometry includes

`vehicleCollisionParts()` builds three separately reported vehicle groups:

- **Tractor:** tractor body polygon, wheel footprints, and configured auxiliary envelopes.
- **Cab:** cab polygon with configured horizontal-motion envelope, plus left/right mirror components when `mirrorOutboard` is measured and configured.
- **Semi-trailer:** trailer body polygon, wheel footprints for the three geometric axle locations, and configured auxiliary envelopes.

When steering orientation is unknown, the front steering-wheel footprint is replaced by a circumscribed orientation-independent envelope. The planner also calculates a cab/mirror radius for displacement-rate bounds. These are conservative geometric devices only within the configured dimensions and assumptions; they do not infer missing dimensions.

## What trajectory clearance analysis does

`createClearanceChecker()` compares each collision component with validated obstacle polygons and retains separate cab-mirror clearance diagnostics. Where vertical intervals are supplied and can be evaluated against the configured road-surface model, the checker also reports vertical separation; otherwise it retains an explicit unverified/unknown status rather than treating missing vertical data as clear.

`analyzeTrajectoryClearance()` evaluates the supplied route states and each adjacent segment. It requires a positive `stepDistance`, rejects a chord displacement larger than that step, and computes a per-part displacement-rate lower bound from the previous sampled clearance. Mirror displacement is bounded using the cab/mirror rate. The output distinguishes sampled clearance from segment lower-bound diagnostics.

This is not a continuous collision proof for arbitrary motion between states. Its usefulness depends on valid state metadata, configured geometry, obstacle coverage, uncertainty bounds, steering/gear data, road-surface assumptions and the validity of the displacement-rate model.

## Explicit gaps and restrictions

1. **Trailer yaw dynamics:** `trailerDynamicsModelStatus()` still reports `equivalent-single-axle-low-speed-kinematic`. The three axle centres are geometric/collision locations, not three independent yaw constraints.
2. **Tyre/road physics:** independent self-steering axle kinematics, lift-axle state, suspension/load transfer, tyre deformation, lateral scrub forces and tyre-road contact forces are not solved.
3. **Vehicle-specific calibration:** fallback geometry values may support illustrative display, but they are not evidence for the installed Volvo FH, fifth-wheel pivot, mirrors, cab envelope or a particular trailer.
4. **Mirror coverage:** mirror polygons are absent when no positive measured `mirrorOutboard` is configured. A missing mirror measurement must not be interpreted as zero physical projection for an operational assessment.
5. **Auxiliary hardware:** hub, brake chamber, suspension and other protrusions are represented only when measured auxiliary envelopes are supplied and validated.
6. **Obstacle completeness:** camera-derived or manually entered obstacles are only as complete and accurate as their measurement provenance, pose, vertical interval and uncertainty. Unknown vertical separation is not a verified clearance.
7. **Finite route samples:** segment bounds rely on the current kinematic displacement-rate model and supplied route-step metadata. They do not model unobserved moving obstacles, tyre forces, suspension transients or all possible intermediate states.

## Required next validation work

- Existing unit tests verify that configured left/right mirror components are present and that mirror components are omitted when no outward projection is configured. Add planner-level clearance regressions proving those components affect the reported left/right obstacle clearances, and that missing mirror geometry keeps operational recommendation blocked.
- Existing geometry tests cover unequal adjacent tridem spacing, per-axle track and dual-tyre spacing, and all three axle wheel footprints. Extend these into route-clearance tests with asymmetric obstacle placements so each axle's swept path is exercised independently.
- Validate body, wheel, mirror and auxiliary envelopes against surveyed reference points on the actual tractor/trailer.
- Compare forward and reverse predicted paths with repeated closed-course measurements at low speed, with a qualified spotter.
- Predeclare residual and clearance tolerances. Invalidate the profile if measurements, loading, ride height, axle-lift state, tyre configuration or steering configuration change.
- Keep live-scan operational recommendations blocked while the trailer dynamics model is not safety-grade and physical validation is incomplete.

## Safety boundary

A passing unit test or finite uncertainty-scenario sweep is not a guarantee of collision avoidance. This audit does not certify autonomous control or replace the driver, mirrors, spotter or direct site inspection. No runtime defaults, planner behaviour, camera code, `voice.js` or voice assistant are changed by this document.
