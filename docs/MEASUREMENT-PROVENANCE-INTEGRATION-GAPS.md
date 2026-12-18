# Measurement provenance → vehicle physics integration gaps

Status: audit note for PR #172. This document does not connect the registry to the planner and does not approve any vehicle geometry.

## Why integration is not yet safe

`measurement-provenance.js` currently defines 25 baseline geometry parameter keys. A profile using the `tire-centres` representation replaces the corresponding per-axle group-width keys with axle-specific tire-centre-spacing keys and requires `tireWidth`. `vehicle-physics.js` consumes a wider parameter surface for bounded clearance and swept-envelope calculations. A structurally complete registry therefore does **not** mean that all clearance-relevant physics inputs have provenance.

The current registry must remain advisory/structural only. In particular, its `verified` and `safetyApproval` outputs must remain false until evidence authenticity, instrument calibration, reviewer authority, and engineering sign-off are established outside the browser.

## Code-level audit findings

The following behaviors were confirmed in the current `vehicle-physics.js` source:

- `vehicleGeometryCalibrationStatus()` requires positive uncertainty for the core tractor/trailer dimensions, the two adjacent axle spacings, steering/track geometry, tire dimensions, cab and outer-body dimensions, and the overall footprint uncertainty.
- `obstacleClearanceGeometryStatus()` combines geometry and wheel checks, but explicitly filters track entries from the geometry list because `wheelClearanceGeometryStatus()` checks those tracks separately. The adapter must preserve this two-part contract; checking only `missingGeometryBounds` is insufficient.
- For each trailer axle, wheel clearance accepts a measured axle-specific tire-center spacing or a measured axle-specific group width; a common trailer group width can serve as a fallback where the per-axle geometry is not supplied. The 25-key baseline registry requires three axle-specific group-width records by default. A `tire-centres` profile replaces the selected axle's group-width key with its tire-center-spacing key and adds the shared `tireWidth` requirement. The mapping must remain conditional on the selected footprint representation, not a blind one-to-one list.
- `validateVehicleParams()` contains legacy illustration defaults for some tractor/cab dimensions and for `trailerKingpinToFront`. A successful generic parameter validation must never be treated as proof that these values were measured. Bounded-clearance status has separate uncertainty requirements.
- `obstacleClearanceGeometryStatus()` currently requires a positive mirror outboard value. Therefore mirror geometry is not merely optional for that clearance entry point, even if a future UI mode might hide mirrors. Any mode-specific adapter must be reconciled with the actual obstacle-clearance contract before it can relax this requirement.
- The physics API reports `measurementProvenanceVerified:false`; the registry's structural eligibility must not overwrite that value or be promoted into a safety approval.

## Known schema gaps

The following physics inputs are not represented as distinct required registry records today:

- Tractor geometry used by clearance: `tractorFrontTrack`, `tractorSteeringTrack`, `tractorRearTrack`, `tractorFrontOverhang`, `tractorRearOverhang`, `tractorBodyWidth`, and `cabOffset`.
- Wheel envelopes: `tractorRearTireCenterSpacing`, `trailerAxle1TireCenterSpacing`, `trailerAxle2TireCenterSpacing`, `trailerAxle3TireCenterSpacing`, `tireLength`, and `tireWidth` (the latter is required by the selected tire-centres representation).
- Vertical and body-motion envelopes: `suspensionTravel`, `cabMountVerticalTravel`, `mirrorVerticalDeflection`, `cabMountHorizontalMotion`, and `mirrorHorizontalDeflection`.
- Physics exposes `trailerKingpinToFront` separately. The registry key `kingpinAxles` is not proven to have identical semantics or a compatible reference frame; do not map these names by assumption.

Some listed physics inputs are conditional: whether they are required depends on the selected clearance mode, enabled body profiles, wheel-envelope method, and obstacle geometry. A future adapter must derive the required set from the actual planner configuration, not blindly mark every optional parameter mandatory.

## Required adapter contract before planner integration

1. Define an explicit, versioned mapping from each registry key to one physics parameter, SI unit, and coordinate frame. Reject ambiguous mappings.
2. Build the required measurement set from the exact active clearance features and the actual requirements of the selected physics entry point (body, mirrors, wheels, vertical profiles, suspension and cab motion).
3. Preserve per-parameter uncertainty as a bounded interval and pass it to the existing physics uncertainty APIs. Never silently replace missing uncertainty with zero or a rendering fallback.
4. Check cross-parameter geometry constraints and frame consistency before constructing physics parameters.
5. Invalidate structural review eligibility whenever a value, uncertainty, method, source, evidence reference, frame, vehicle identity, or footprint representation changes.
6. Keep provenance authentication and engineering approval as separate trusted processes. Client-supplied strings, timestamps, and reviewer names are not authentication.
7. Add fail-closed integration tests proving that each missing active parameter blocks bounded-clearance status and manoeuvre recommendations. Include tests for both supported trailer tire-envelope representations and the axle-track filtering contract.
8. Keep legacy visual defaults available only to explicitly labelled visualization paths; they must not enter a bounded-clearance result without measured values and positive uncertainty.

## Validation boundary

Passing registry unit tests proves only the validator's deterministic behavior for supplied records. It does not prove that the measurements are genuine, that the parameter mapping is correct for a specific Volvo FH/trailer, that the swept-volume analysis is continuous, or that a real manoeuvre is collision-free.

No measured VIN-specific dimensions are available in this repository audit. Do not populate production calibration with synthetic fixture values. Keep PR #172 in Draft until the adapter, independent evidence workflow, physical measurements, and closed-site validation are reviewed.


## Exact runtime requirement audit (main `vehicle-physics.js`)

This table is derived from the current implementations of
`vehicleGeometryCalibrationStatus()`, `wheelClearanceGeometryStatus()`,
and `obstacleClearanceGeometryStatus()` on `main` (physics source blob
`728852e96bae752b6861234c403726e593d1c772`). It is a code contract, not a
claim that any value has been measured.

| Runtime input / condition | Exact requirement in the clearance entry point | Registry / adapter implication |
|---|---|---|
| Tractor and trailer dimensions, axle spacings, cab/body bounds, tire length and footprint bound | Nominal values plus finite positive uncertainty; adjacent trailer spacings are checked independently or through the documented common-spacing fallback | Keep the mapping explicit and preserve the matching uncertainty key; do not infer one spacing from another |
| Front/rear tractor tracks and all three trailer axle tracks | Positive measured track and positive uncertainty; individual trailer track may fall back to common `trailerTrack` | Preserve the separate wheel-status check; do not filter track diagnostics out of the overall result |
| Tractor rear dual-wheel envelope | Either `tractorRearTireCenterSpacing` with its uncertainty or `tractorRearTireGroupWidth` with its uncertainty | The selected representation must be explicit; a display fallback is not evidence |
| Each trailer dual-wheel envelope | For each axle, axle-specific tire-centre spacing or group width with its uncertainty; a common trailer group width can be used only when the physics helper says that representation is active | Requirements are conditional per axle and must be generated from the profile; test mixed three-axle representations |
| Mirrors | `obstacleClearanceGeometryStatus()` unconditionally requires `mirrorOutboard > 0`; if positive, the calibration function also requires uncertainty for outboard, longitudinal position and length, and horizontal deflection | Registry currently permits `mirrorOutboard = 0` at its lower bound. That record may pass structural validation but cannot satisfy this clearance entry point. Do not equate structural validity with clearance eligibility |
| Cab horizontal motion | `cabMountHorizontalMotion` is checked unconditionally by `vehicleGeometryCalibrationStatus()` | It is a current unconditional gap for this entry point, not merely an optional future feature |
| Mirror horizontal deflection | Required when `mirrorOutboard > 0` | Conditional requirement must follow the active mirror envelope |
| Suspension travel | Required when a vertical tractor-body, trailer-body, cab, mirror, or axle-attached auxiliary envelope is enabled | Derive from the selected vertical profiles and auxiliary-envelope configuration |
| Cab mount vertical travel | Required when cab or mirror vertical profiles are active | Validate its structured displacement and uncertainty contract, not just truthiness |
| Mirror vertical deflection | Required when mirror vertical profile is active and mirrors are present | Validate left and right bounds independently |
| Auxiliary envelopes | If supplied, each entry needs explicit longitudinal/lateral/heading offsets and positive uncertainty; entries with vertical bounds also need both z bounds and positive vertical uncertainty | Treat every supplied auxiliary envelope as active data that must be validated; never silently ignore malformed entries |

### Mirror projection mismatch — addressed on this branch

The registry now marks `mirrorOutboard` with an exclusive lower bound at 0 m.
Its complete uncertainty interval must also remain strictly above 0 m. This
matches the current `obstacleClearanceGeometryStatus()` contract without
inventing a positive engineering minimum. The implementation and regression
coverage are in commits `07e18f0d54615bd83fe4e8f7f4ea3e86e0e11750` and
`3ccb1ff8cf1daec48698c7dabe22007558594a5f`.

This policy is appropriate only for the current entry point, which always
models physical mirrors. A no-mirror clearance profile would require a
separately versioned physics API and tests; omission of the mirror record
must not silently disable mirror geometry.

### Adapter acceptance tests still required

- Assert that the generated required set covers every unconditional input
  above for the exact `obstacleClearanceGeometryStatus` entry point.
- Assert conditional activation/deactivation for each vertical profile and
  for mirrors, including malformed-but-truthy motion objects.
- Regression now asserts that zero `mirrorOutboard` and an uncertainty interval touching zero are rejected; retain this coverage.
- Assert that every required parameter maps to exactly one physics field and
  its uncertainty field; unknown or unmapped active inputs block adaptation.
- Assert that the combined result includes both geometry and wheel diagnostics.
- Keep `physicsParameters: null`, `provenanceVerified: false`,
  `safetyApproval: false`, and `plannerEligible: false` until a separate
  trusted evidence/authentication and engineering approval path exists.

## Coordinate-frame semantics — required before any geometry adaptation

The current profile bridge compares the trimmed `coordinateFrame` strings on
required records with the profile's `coordinateFrame` string. This is only
label equality. It is not a transform, does not establish a common origin,
and does not prove that the axes are aligned. A shared label such as
`vehicle-longitudinal-centreline-v1` is insufficient evidence on its own.

Before implementing a transform-capable adapter, each frame definition must
be versioned and carry an independently reviewed physical definition:

- stable frame identifier and schema version;
- physical origin/datum definition (for example, a surveyed tractor datum,
  fifth-wheel pivot, or trailer kingpin datum), including its location on the
  actual vehicle;
- axis directions, handedness, and units;
- an explicit rigid transform to the selected vehicle reference frame, with
  a declared transform convention and source frame / target frame identifiers;
- calibration/evidence reference, instrument and method metadata, uncertainty
  for translation and orientation, measurement date, and independent review.

For a rigid homogeneous transform, validation must reject non-finite entries,
a malformed last row, non-orthonormal rotation, and a rotation determinant
other than +1 within a documented numeric tolerance. Transform composition
must verify frame identifiers and direction at every edge. Do not silently
reinterpret a transform as its inverse.

A valid mathematical transform still does not authenticate the survey or
prove its physical datum. Keep evidence authentication, instrument
calibration, reviewer authority, and engineering sign-off outside
browser-supplied metadata. Until those trusted checks exist, frame assessment
may report structural consistency only and must not set provenance verified,
safety approval, or planner eligibility.

Required tests before adding transform support:

1. Same frame label with absent descriptor remains blocked.
2. Same label but conflicting descriptor versions or datum definitions is
   rejected.
3. Non-finite, reflected, non-orthonormal, singular, and malformed transforms
   are rejected.
4. Transform direction and composition are tested with non-commuting
   translation/rotation fixtures and explicit source/target identifiers.
5. Missing uncertainty on translation or orientation blocks bounded
   clearance.
6. A structurally valid synthetic transform never authenticates evidence or
   enables the planner.



## Planner trajectory model boundary — rechecked 2026-12-18

The current `wheelTireTrajectoryDiagnostics()` implementation reports
`model: 'rigid-body tire-center kinematic proxy'` and its trailer diagnostics
report `model: 'single-equivalent-trailer-axle-group'`. The shared vehicle
geometry resolves three longitudinal trailer-axle offsets and can report
individual axle/tire tracks, but the trailer heading remains one rigid-body
heading for the whole semitrailer.

The implementation explicitly does not model independent axle steering,
suspension compliance, tire deformation, lateral slip, load transfer, or
contact forces. The composite Simpson refinement indicator is not a certified
integration-error bound. Sampled chord travel can under-estimate curved path
length. These outputs are useful diagnostics for the declared kinematic model,
not a validated swept-volume guarantee for a loaded real tridem combination.

Before using these diagnostics for a side/direction recommendation, retain
fail-closed behavior unless all of the following are available: calibrated
tractor and trailer datums, measured kingpin/fifth-wheel geometry, individual
axle spacing and track data, tire/dual-wheel envelopes, steering and gear
control history for every route segment, obstacle and gate uncertainty, and
independent validation against surveyed manoeuvres. A recommendation must
compare both sides and both travel directions using the same validated inputs;
otherwise it must report insufficient evidence rather than rank a side.


## Planar transform implementation status — checked 2026-12-18

The feature branch now contains `geometry-frame-transform.js` and
`geometry-frame-compose.js`, with corresponding Node tests:
`tests/geometry-frame-transform.test.js` and
`tests/geometry-frame-compose.test.js`. This supersedes the earlier wording
above that listed transform tests only as future work: the planar transform
utilities and their unit tests have since been added.

Verified file blob SHAs at this check:
- `geometry-frame-transform.js`: `51d0b39f98c2bb05210dd7eab3075eb07ddd1553`
- `geometry-frame-compose.js`: `796993527a6d3cb394fb3450a0a9f82ba674277c`
- `tests/geometry-frame-transform.test.js`: `aa350aeae843f2387d5b65a777e767cdd5b0f6e1`
- `tests/geometry-frame-compose.test.js`: `3abb8b3b66d52a3f4f2255114ea84c75f30de846`

The utilities are planar XY transforms (metres, right-handed, +X forward,
+Y left), not a 3D rigid-body frame graph. They are present on
`feat/measurement-provenance-registry-v1`, but are absent from `main` and
are not called by `measurement-physics-adapter.js`. The adapter still compares
frame labels, keeps `physicsParameters: null`, and returns
`provenanceVerified: false`, `safetyApproval: false`, and
`plannerEligible: false`.

Accordingly, passing transform unit tests demonstrates only the correctness
of synthetic planar transform operations. It does not show that the real
tractor, fifth-wheel, kingpin, trailer, camera, or gate datums have been
surveyed or transformed into a common frame. Do not remove the adapter's
blockers or treat transform tests as calibration evidence. Full XYZ pose,
roll/pitch, physical datum validation, and trusted evidence authentication
remain separate work.

CI was checked for commit
`70b65fbcf977f09aa141f896a39f2bc4651225fd`: both the general TruckVision
checks (run 50352599924) and Vehicle physics tests (run 50352599965) completed
successfully on the PR event. These checks do not validate physical vehicle
handling or real-device camera behavior.
