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
