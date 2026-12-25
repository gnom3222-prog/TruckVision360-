# Planner UI safety-grade wiring audit — 2026-12-25

## Scope and inspected revision

This is a source-level integration audit of `main` at
`5c4c752565792cc6b49c704fdb61cd10aed2d56b`. It is not a physical-vehicle
validation report.

Inspected:
- `truckvision.js` — `buildRoute()` and `runPlannerWorker()`
- `planner-worker.js` — message handler and planner invocation
- `articulated-planner.js` — `validateSafetyGradeEligibility()` and
  `validatePlanOptions()`
- `vehicle-physics.js` — `trailerDynamicsModelStatus()`

## Observed request path

1. `buildRoute()` assembles the route request with the current vehicle
   parameters, obstacles, gate geometry, uncertainty bounds and search limits.
2. That request is passed to `runPlannerWorker(options, onProgress)`.
3. `runPlannerWorker()` forwards the object unchanged as
   `worker.postMessage({id: requestId, options})`.
4. `planner-worker.js` reads `data.options` and spreads it into
   `planAlternativesWithVehicleParameterBounds()`.

The inspected `buildRoute()` request does not set `requireSafetyGrade`.
Therefore the fail-closed validation added in PR #206 is only activated by
callers that explicitly set `requireSafetyGrade: true`. The current browser
route-planning path remains the diagnostic/virtual-planning path by default.

## Current safety boundary

- `trailerDynamicsModelStatus()` describes the trailer yaw approximation as
  `equivalent-single-axle-low-speed-kinematic`.
- Three axle centres are represented as geometric/collision locations; they
  are not three independent yaw constraints.
- The model reports `safetyGradeEligible: false`, including when an axle
  configuration is declared. A declaration is metadata, not calibration.
- PR #206 adds an opt-in fail-closed gate; it does not change default planning.
- The UI's initial recommendation-card fallback says that the recommendation
  relates only to the virtual model. This must remain explicit in any future
  result-state rendering.

## Required follow-up before presenting a real-world recommendation

1. Keep diagnostic route planning distinct from a validated safety-grade
   recommendation in both API and UI.
2. When real-world recommendation mode is introduced, set
   `requireSafetyGrade: true` at the trusted application boundary and show a
   clear blocked state until the physical model has been calibrated and
   independently validated.
3. Do not mark the equivalent-single-axle model eligible merely because the
   trailer configuration is labelled fixed-bogie, self-steering or lift-axle.
4. Validate tractor, fifth-wheel, trailer and axle datums against the actual
   vehicle; test forward and reverse trajectories against measured references.
5. Keep all axle collision envelopes, cab/mirror envelopes, vertical clearance
   and measurement uncertainty in the conservative clearance assessment.
6. Treat numerical convergence and automated tests as software evidence only;
   they do not prove physical accuracy or safe operation.

## Explicit non-claims

This audit does not establish a correct three-axle tyre-force model, a safe
manoeuvre, camera measurement accuracy, or successful operation on a physical
iPhone. No runtime code, `voice.js`, or voice-assistant behavior is changed.
