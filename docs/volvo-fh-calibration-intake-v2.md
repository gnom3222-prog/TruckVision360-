# Volvo FH 4x2 + tridem semi-trailer — vehicle-specific calibration intake

Status: **not calibrated until every required item below has evidence**.

This checklist separates public model-range dimensions from measurements of the actual tractor/trailer combination. It is an intake and acceptance contract, not a source of assumed vehicle dimensions.

## 1. Identify the exact tractor

Record, with a photograph or document reference where possible:

- VIN (store privately; do not commit it to this repository).
- Model year, FH generation, cab variant and market.
- Chassis/tractor type code and wheelbase.
- Chassis height, front and rear suspension types, ride-height setting.
- Front and drive tyre size, wheel/rim configuration and measured track.
- Fifth-wheel manufacturer/model, mounting position and height.
- Current fifth-wheel adjustment position, if sliding.
- Tractor loading state and fuel/load condition during measurement.

A Volvo model-range sheet is only a configuration-scoped reference. Do not treat its dimensions A, D, F, N or WB as the installed vehicle geometry without matching the drawing's datums and the actual build. In particular, do not map Volvo's F value directly to `hitchOffset`.

## 2. Establish one coordinate frame

Use metres and a documented right-handed frame:

- Origin: centre of the tractor drive-axle ground-contact line.
- +X: forward along the tractor longitudinal centreline.
- +Y: vehicle left.
- +Z: upward.
- Heading zero: +X; positive yaw: counter-clockwise viewed from above.

Record the physical datum and measurement method for every coordinate. If the software uses another frame, document the transform explicitly and test it.

## 3. Required tractor measurements

| Model input / geometry | Evidence required | Acceptance |
|---|---|---|
| `wheelbase` | front axle centre to drive axle centre | measured, uncertainty recorded |
| Fifth-wheel pivot position | kingpin coupling pivot relative to drive axle centre | measured with installed fifth wheel |
| `hitchOffset` | only after source-code sign/datum mapping is documented | never inferred from Volvo F alone |
| Cab footprint | front/rear/left/right extents in tractor frame | measured or verified drawing |
| Mirrors | outermost and longitudinal extents on both sides | include deployed mirrors |
| Tractor rear/front envelope | body/chassis/coupling relevant extents | measured; do not substitute chassis length |
| Steering geometry | steering axle track and validated steering-angle convention | source and uncertainty recorded |

## 4. Required semi-trailer measurements

Measure the actual trailer, not a generic three-axle template:

- Kingpin pivot to front body plane and to front-most body point.
- Kingpin pivot to centre of axle 1, 2 and 3, independently.
- Axle 1–2 and 2–3 spacing independently.
- Track and tyre-group envelope for each axle independently.
- Body width and length, including corner posts, rear doors, bumpers and accessories.
- Wheel/tyre dimensions and dual-wheel spacing where the swept envelope models them.
- Landing gear, side guards and any other protrusions relevant to clearance.
- Loaded/unloaded state, axle-lift state, suspension/ride-height state.
- Steering/self-steering axle type and operating condition, if fitted.

Do not assume equal axle spacing, equal tracks, identical tyre envelopes or a fixed tridem group unless measured evidence supports it.

## 5. Measurement provenance and uncertainty

For every value, retain:

- value and unit;
- datum points and coordinate frame;
- method/instrument and calibration status;
- source (drawing identifier, measurement record, or photograph reference);
- date and loading/ride-height condition;
- repeat measurements;
- estimated uncertainty and how it was derived;
- reviewer/confirmation state.

Uncertainty must be positive when the value is not exact. Missing uncertainty means **unknown**, not zero. Do not silently clamp an uncertainty interval to model limits. Reject inconsistent, non-finite, or physically impossible intervals.

Do not commit VINs, registration documents, identifiable plates or private customer data.

## 6. Software mapping and validation gate

Before enabling vehicle-specific planning:

1. Map each measured datum to the exact parameter in `vehicle-physics.js`; document sign and origin.
2. Confirm `kingpinAxles`, `trailerKingpinToFront`, `trailerAxleSpacing12` and `trailerAxleSpacing23` are independently sourced.
3. Confirm the three axle tracks and tyre envelopes are measured or explicitly marked unavailable.
4. Run geometry validation and parameter-bound validation.
5. Run forward and reverse integration convergence tests.
6. Run swept-body and individual-wheel clearance checks with obstacles.
7. Run parameter and initial-pose sensitivity checks; a stable result over sampled scenarios is not a continuous safety proof.
8. Keep operational recommendations disabled if a required datum, uncertainty, wheel envelope, sensor provenance or model capability is missing.

## 7. Physical validation before operational use

On a closed test area, with a qualified spotter and low speed:

- Verify measured wheel/kingpin/axle positions against the rendered geometry.
- Record forward and reverse paths at several steering inputs.
- Compare tractor yaw, trailer yaw, articulation angle and each axle path.
- Test both left and right manoeuvre starts with repeatable initial poses.
- Measure minimum body, mirror, tyre and wheel clearances.
- Compare prediction residuals against predeclared tolerances.
- Stop and invalidate the calibration if residuals exceed tolerance or the loading/ride-height/configuration changes.

No software-only test, public brochure, camera measurement or finite scenario sweep establishes a guarantee against collision. This intake does not authorize autonomous steering or replace the driver, spotter, mirrors or direct site inspection.
