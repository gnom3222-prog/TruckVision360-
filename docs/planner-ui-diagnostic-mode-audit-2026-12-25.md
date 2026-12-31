# Planner UI safety-grade wiring audit — 2026-12-25

## Scope and inspected revision

This is a source-level integration audit of `main` at
`5c4c752565792cc6b49c704fdb61cd10aed2d56b`. It is not a physical-vehicle
validation report.

Inspected:
- `truckvision.js` — `buildRoute()` and `runPlannerWorker()`
- `planner-worker.js` — message handler and planner invocation
- `articulated-planner.js` and `vehicle-physics.js` on `main`
- PR #204 and PR #206 diffs separately

## Observed request path on main

1. `buildRoute()` assembles the route request with vehicle parameters,
   obstacles, gate geometry, uncertainty bounds and search limits.
2. That request is passed to `runPlannerWorker(options, onProgress)`.
3. `runPlannerWorker()` forwards the object unchanged as
   `worker.postMessage({id: requestId, options})`.
4. `planner-worker.js` reads `data.options` and spreads it into
   `planAlternativesWithVehicleParameterBounds()`.

The inspected `buildRoute()` request does not set `requireSafetyGrade`.
More importantly, the current `main` revision does not contain
`validateSafetyGradeEligibility()` or a `requireSafetyGrade` validation
branch in `articulated-planner.js`. Those changes exist in PR #206's head
(`be48cb92...`), which is based on PR #204's head
(`08def939...`), not on the current mainline. PR #207 is another dependent
test branch. They are open draft PRs and are not part of the inspected main
revision.

Therefore it would be inaccurate to describe the fail-closed gate as already
present in the deployed/main browser path. The current mainline route planner
has no such gate. The browser path remains diagnostic/virtual planning only.

## Current safety boundary

- PR #204 adds a diagnostic status describing the trailer yaw approximation
  as `equivalent-single-axle-low-speed-kinematic`.
- Three axle centres are represented as geometric/collision locations; they
  are not three independent yaw constraints.
- That model status reports `safetyGradeEligible: false`, including when an
  axle configuration is declared. A declaration is metadata, not calibration.
- PR #206 adds an opt-in fail-closed gate on top of PR #204, but it is not
  merged into main and does not change the mainline planner.
- PR #207 adds tests for the gate across alternative planner entry points,
  but it is also an open dependent PR, not mainline behavior.
- The UI's recommendation-card fallback says that a recommendation relates
  only to the virtual model. Keep that boundary explicit in future rendering.

## Required follow-up before presenting a real-world recommendation

1. Review and integrate PR #204, #206 and #207 in dependency order, after
   checking their complete diffs and CI.
2. In a separate runtime change, set `requireSafetyGrade: true` at the
   trusted application boundary for any future real-world recommendation
   mode; do not silently convert the diagnostic mode into a safety claim.
3. Show a clear blocked state until the physical model has been calibrated
   and independently validated.
4. Do not mark the equivalent-single-axle model eligible merely because the
   trailer configuration is labelled fixed-bogie, self-steering or lift-axle.
5. Validate tractor, fifth-wheel, trailer and axle datums against the actual
   vehicle; test forward and reverse trajectories against measured references.
6. Keep axle collision envelopes, cab/mirror envelopes, vertical clearance
   and measurement uncertainty in the conservative clearance assessment.
7. Treat numerical convergence and automated tests as software evidence only;
   they do not prove physical accuracy or safe operation.

## CI and deployment note for this documentation PR

The GitHub Actions checks for this documentation-only PR completed
successfully (syntax checks and unit/smoke tests). The Cloudflare Pages
preview reported a successful deployment. The Cloudflare Workers integration
reported a failed build and no Worker deployment for this commit; its build
log must be inspected separately before claiming Worker deployment success.

## Explicit non-claims

This audit does not establish a correct three-axle tyre-force model, a safe
manoeuvre, camera measurement accuracy, or successful operation on a physical
iPhone. No runtime code, `voice.js`, or voice-assistant behavior is changed.
