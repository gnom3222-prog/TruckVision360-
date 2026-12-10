# Measurement provenance → vehicle physics integration gaps

Status: audit note for PR #172. This document does not connect the registry to the planner and does not approve any vehicle geometry.

## Why integration is not yet safe

`measurement-provenance.js` currently validates a 19-key registry. `vehicle-physics.js` consumes a wider parameter surface for bounded clearance and swept-envelope calculations. A structurally complete registry therefore does **not** mean that all clearance-relevant physics inputs have provenance.

The current registry must remain advisory/structural only. In particular, its `verified` and `safetyApproval` outputs must remain false until evidence authenticity, instrument calibration, reviewer authority, and engineering sign-off are established outside the browser.

## Known schema gaps

The following physics inputs are not represented as distinct required registry records today:

- Tractor geometry used by clearance: `tractorFrontTrack`, `tractorSteeringTrack`, `tractorRearTrack`, `tractorFrontOverhang`, `tractorRearOverhang`, `tractorBodyWidth`, and `cabOffset`.
- Wheel envelopes: `tractorRearTireCenterSpacing`, `trailerAxle1TireCenterSpacing`, `trailerAxle2TireCenterSpacing`, `trailerAxle3TireCenterSpacing`, `tireLength`, and `tireWidth`.
- Vertical and body-motion envelopes: `suspensionTravel`, `cabMountVerticalTravel`, `mirrorVerticalDeflection`, `cabMountHorizontalMotion`, and `mirrorHorizontalDeflection`.
- Physics exposes `trailerKingpinToFront` separately. The registry key `kingpinAxles` is not yet proven to have identical semantics or a compatible reference frame; do not map these names by assumption.

Some listed physics inputs are conditional: whether they are required depends on the selected clearance mode, enabled body profiles, wheel-envelope method, and obstacle geometry. A future adapter must derive the required set from the actual planner configuration, not blindly mark every optional parameter mandatory.

## Required adapter contract before planner integration

1. Define an explicit, versioned mapping from each registry key to one physics parameter, SI unit, and coordinate frame. Reject ambiguous mappings.
2. Build the required measurement set from the exact active clearance features (body, mirrors, wheels, vertical profiles, suspension and cab motion).
3. Preserve per-parameter uncertainty as a bounded interval and pass it to the existing physics uncertainty APIs. Never silently replace missing uncertainty with zero or a rendering fallback.
4. Check cross-parameter geometry constraints and frame consistency before constructing physics parameters.
5. Invalidate the structural review eligibility whenever a value, uncertainty, method, source, evidence reference, frame, or vehicle identity changes.
6. Keep provenance authentication and engineering approval as separate trusted processes. Client-supplied strings, timestamps, and reviewer names are not authentication.
7. Add fail-closed integration tests proving that each missing active parameter blocks bounded-clearance status and manoeuvre recommendations.

## Validation boundary

Passing registry unit tests proves only the validator's deterministic behavior for supplied records. It does not prove that the measurements are genuine, that the parameter mapping is correct for a specific Volvo FH/trailer, that the swept-volume analysis is continuous, or that a real manoeuvre is collision-free.

No measured VIN-specific dimensions are available in this repository audit. Do not populate production calibration with synthetic fixture values. Keep PR #172 in Draft until the adapter, independent evidence workflow, physical measurements, and closed-site validation are reviewed.
