# Planar frame transform scope and integration boundary

Status: code audit note for PR #172. This document corrects the distinction between the standalone planar transform helpers and the measurement-provenance pipeline.

## What exists

The branch contains:

- `geometry-frame-transform.js`: validates a planar rigid transform, transforms XY points, computes the nominal inverse, and propagates caller-supplied axis-aligned XY uncertainty bounds.
- `geometry-frame-compose.js`: composes two planar transforms when the declared frame chain matches and combines supplied XY translation bounds.
- Unit tests for point transforms, inverse round trips, composition, malformed inputs, and selected uncertainty cases.

The contract is explicitly planar: metres, right-handed coordinates, +X forward, +Y left, yaw in radians. It has no Z coordinate, roll, pitch, suspension pose, or 3D rigid-body transform.

## What is not established

The presence of these helper modules does **not** mean that measurement records are transformed before entering the physics adapter:

1. `measurement-provenance.js` validates record metadata and checks that accepted required records use one common frame label. It does not apply a transform to those records.
2. `measurement-physics-adapter.js` maps matching registry names to candidate physics values, but keeps `physicsParameters: null`, `provenanceVerified: false`, `safetyApproval: false`, and `plannerEligible` unavailable/disabled.
3. No authenticated calibration artifact currently binds a measured tractor datum, fifth-wheel datum, kingpin datum, and trailer datum to these transform objects.
4. A planar transform cannot carry vertical clearances or the cab, mirror, chassis, and suspension motion envelopes. Those remain separate 3D/vertical geometry requirements.
5. The helper's caller-supplied translation bounds are not evidence that the underlying survey or calibration was performed correctly.

Therefore, do not describe the transform helpers as a completed 3D coordinate-frame integration or as proof that the tractor and trailer measurements share a physically calibrated datum.

## Required next integration work

- Define named, versioned physical datums for the tractor, fifth wheel, kingpin, and trailer, including surveyed origin and orientation.
- Store transform provenance and independent calibration review separately from operator-entered measurement strings.
- Bind transform uncertainty to the evidence and calibration process; do not allow omitted bounds to become zero.
- Add an explicit 3D transform/pose contract before using vertical geometry. Keep planar helpers limited to XY operations.
- Add adapter tests proving that a mismatched or uncalibrated frame cannot produce planner-ready physics parameters.
- Validate the complete transform chain against independent survey control points and a measured vehicle/trailer combination.

## Safety boundary

Current transform tests are deterministic software tests with synthetic values. They do not authenticate measurements, calibrate a real Volvo FH 4x2 and tridem semi-trailer, validate tyre scrub or suspension kinematics, or prove continuous swept-volume clearance. Keep planner eligibility and safety approval blocked until the complete evidence and physical validation chain is independently reviewed.
