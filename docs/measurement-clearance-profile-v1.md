# Clearance measurement profile contract v1

Status: design contract only. This document does not unlock the planner, authenticate evidence, or approve vehicle geometry.

## Purpose

Define the boundary between the 19-record provenance registry and the wider input surface consumed by `vehicle-physics.js`. A registry that is complete for its own schema is not automatically complete for a selected clearance calculation.

## Profile identity

Every future adapter request must name an immutable profile identifier and version. The profile must declare:
- vehicle configuration identity (tractor, axle configuration, trailer and axle count);
- enabled envelope families: body, mirrors, wheels, vertical motion;
- selected wheel-envelope representation per axle;
- coordinate frame and SI units;
- exact physics entry point to be evaluated.

Unknown profile versions and unknown feature flags fail closed.

## Requirement groups

### Tractor and trailer body envelope

The profile must obtain measured nominal values and positive bounded uncertainty for every input required by `vehicleGeometryCalibrationStatus()` and `obstacleClearanceGeometryStatus()`. Do not substitute legacy visualization defaults. Keep `trailerKingpinToFront` distinct from `kingpinAxles`; they have different semantics until a surveyed mapping proves otherwise.

### Wheel envelope

The selected representation must be explicit:
- trailer axle 1, 2 and 3: either a measured axle-specific tire-centre spacing plus tire width, or a measured axle-specific group width; where the physics implementation permits it, a measured common trailer group width may be the declared fallback;
- tractor rear wheel group: use the representation supported by the selected physics path;
- all used nominal dimensions require corresponding uncertainty bounds.

Do not require mutually exclusive representations simultaneously. Do not silently use the illustrative tire-width fallback for bounded clearance.

Track/axle geometry and wheel-envelope geometry are separate validation responsibilities. Preserve the physics contract that track inputs are filtered from the body-geometry list only because the wheel-clearance validator checks them separately. Both validators must pass.

### Mirrors and moving/vertical envelopes

If the selected obstacle-clearance entry point requires mirror outboard geometry, it remains mandatory even if a UI hides the mirror overlay. When vertical or motion envelopes are enabled, require the corresponding measured travel/deflection inputs (including suspension, cab-mount and mirror motion) with positive uncertainty. A profile may omit a motion family only when the selected physics entry point demonstrably excludes it.

## Mapping rules

1. Each registry key maps to exactly one physics parameter, unit and coordinate frame. Reject ambiguous or inferred aliases.
2. Keep `trailerKingpinToFront` and `kingpinAxles` separate.
3. Preserve each parameter's uncertainty; never replace missing bounds with zero.
4. Validate cross-parameter geometry and the exact active physics validators before producing a candidate parameter set.
5. Any change to a value, uncertainty, source, evidence reference, method, frame, vehicle identity, profile version or wheel representation invalidates prior review eligibility.
6. Structural review eligibility is not evidence authentication. Reviewer identity and evidence strings supplied by a browser are not trusted credentials.
7. Planner release requires independent evidence verification, engineering sign-off and controlled-site validation. The browser registry cannot set these approvals.

## Fail-closed acceptance tests required before implementation can unlock anything

- Unknown profile version or feature flag blocks.
- Every missing active input and every missing positive uncertainty blocks.
- Both supported trailer wheel-envelope representations are tested independently.
- Common trailer group-width fallback is accepted only when the physics function accepts it and all required bounds exist.
- Axle tracks are checked by the wheel validator, not accidentally skipped with body geometry.
- Mirror requirements match the actual selected clearance entry point.
- Legacy defaults never appear in bounded-clearance candidate parameters.
- Mutating any reviewed record invalidates eligibility.
- Even a fully populated synthetic fixture leaves `provenanceVerified` and `safetyApproval` false absent trusted external approval.

## Validation boundary

This contract is an implementation prerequisite, not a calibration. No VIN-specific Volvo FH or trailer dimensions are asserted here. No recommendation of manoeuvre side/direction, collision-free path, or safe clearance may be emitted from this document or a synthetic test fixture.
