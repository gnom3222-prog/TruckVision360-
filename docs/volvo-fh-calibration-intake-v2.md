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

## 8. Left/right starting-side recommendation validation

A recommendation such as “start left, then reverse” is a comparison between explicitly evaluated candidate manoeuvres, not a fixed rule based only on gate position.

For each repeatable initial vehicle pose and measured site layout:

1. Generate both candidate starts (left and right) from the same tractor pose, trailer articulation, gear state, steering state and obstacle map. Record the intended first gear and steering/yaw direction for each candidate.
2. Evaluate the complete tractor, cab, deployed mirrors, trailer body, all three axle groups and tyre envelopes along the whole candidate path. Include the gate posts, lintel/overhead envelope and other measured obstacles.
3. Compare conservative clearance lower bounds, maximum articulation, wheel/axle lateral-scrub proxies, reverse distance, number of direction changes and route length. Keep these metrics separate; do not hide a limiting wheel or mirror behind one aggregate score.
4. Repeat the comparison over the supplied initial-pose and vehicle-parameter uncertainty scenarios. If the preferred side, first gear or first steering direction changes between scenarios, report **no stable starting-side recommendation**.
5. If either candidate has incomplete wheel/obstacle coverage, unknown dimensions, stale camera data, an unvalidated trailer-dynamics model or a clearance interval crossing the required margin, do not label it safe. Explain the missing evidence and require a spotter/direct inspection.
6. When one candidate is preferred only as a diagnostic heuristic, explain the actual reasons (for example: larger sampled mirror clearance, lower articulation exposure, less reverse distance, or fewer direction changes) and state the model limitations. Do not convert a heuristic score into a safety probability.

Closed-course comparison must use the same initial conditions for both starts, a qualified spotter, low speed and measured reference trajectories. Repeat runs in both directions and record prediction residuals and minimum observed clearances. Predeclare acceptance tolerances before the test; invalidate calibration if residuals exceed them or the vehicle/loading/ride-height configuration changes.

The planner's finite uncertainty samples are not a continuous proof over every possible state. A stable sampled result is evidence for further controlled testing only, not a collision-free guarantee.

## 9. Safety boundary

No software-only test, public brochure, camera measurement or finite scenario sweep establishes a guarantee against collision. This intake does not authorize autonomous steering or replace the driver, spotter, mirrors or direct site inspection.


## 10. Official Volvo FH 42T 3A reference — configuration-scoped only

Official source: [Volvo FH D13 4x2 tractor, rear air — FH 42T 3A, reference FH 42T 3A01 8EE, dated 2026-09-25](https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42t3a_8ee_engvt.pdf).

The first-page chassis table publishes these alternatives (millimetres):

| WB | Overall chassis length A | Rear axle centre to cab rear D | Rear overhang N min/max | Fifth-wheel position F |
|---:|---:|---:|---:|---:|
| 3500 | 5880 | 2443 | 825 / 1015 | 375 |
| 3600 | 5980 | 2543 | 825 / 1015 | 375 |
| 3700 | 6080 | 2643 | 825 / 1015 | 375 |
| 3800 | 6180 | 2743 | 825 / 1015 | 375 |

The same sheet identifies a 2500 mm cab width and 3503 mm overall cab height for the shown drawing. It explicitly states that dimensions are for an unladen chassis, CHH-HIGH, with specified 315/80R22.5 tyres; height and cab variants can change the result. The sheet also directs body builders to the separate chassis assembly drawing.

**Critical mapping restriction:** F = 375 mm is the Volvo drawing's fifth-wheel-position datum under EC Directive 96/53. It is not, by itself, the software's signed hitchOffset from the drive-axle ground-contact origin. Do not copy F into hitchOffset. The actual installed fifth-wheel pivot must be measured from the project's declared coordinate origin and uncertainty recorded.

The listed WB alternatives are configuration choices, not evidence of the user's actual wheelbase. Select a row only after matching the tractor's build/specification; verify the installed chassis and cab variant. Volvo market specification pages also show that chassis height and rear axle/suspension options vary, so a generic FH 4x2 label is insufficient to identify geometry.

Source notes:
- Volvo reference drawing and dimensions: https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42t3a_8ee_engvt.pdf
- Volvo Trucks Belgium FH specifications: https://www.volvotrucks.be/nl-be/trucks/alle-modellen/volvo-fh/specifications.html

This section is a source crosswalk, not a calibration record for a particular VIN or vehicle. No dimensions from this table are automatically loaded into runtime defaults.


## 11. Cross-check: a different FH 4x2 model sheet is not interchangeable

A separate Volvo model-range sheet for **FH Gas powered 4x2 Tractor — FH 42TLA2** (reference sheet dated 2026-09-25) publishes a different fifth-wheel-position value: **F = 575 mm** for its WB 3700 and WB 3800 variants. Source: https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42tla2_gbr_eng.pdf.

This does not overwrite the FH 42T 3A / FH42T3A01 8EE table above, which lists F = 375 mm. The sheets identify different model/type configurations. The 200 mm difference is a concrete reason not to infer installed geometry from the generic label “Volvo FH 4x2” or to combine rows from different model sheets. Match the exact tractor type code, powertrain, suspension, chassis drawing and fifth-wheel installation before using any published reference. In all cases, F remains a drawing-specific reference dimension, not an automatic hitchOffset value.


## 12. Public Volvo FH range-page cross-check — 2026-12-30

A fresh check of Volvo Trucks' current FH product page confirms that the FH range is offered with multiple driveline and equipment configurations; the page describes product capabilities but does not identify this project's installed tractor build, fifth-wheel mounting datum, cab/body envelope, or measured steering geometry. Source: https://www.volvotrucks.com/en-en/trucks/models/volvo-fh.html (checked 2026-12-30).

Operational consequence: the public product page is useful for confirming that the FH is a configurable product family, but it is not a substitute for the exact model/type-code drawing and the installed vehicle measurements listed above. Do not populate runtime geometry from generic product-page values or infer a steering radius from the model name. Keep the vehicle-specific calibration gate closed until the tractor's build-specific documentation and measured fifth-wheel/axle/body datums are reconciled.

This cross-check adds no new numeric geometry and does not claim that any specific Volvo FH variant matches the user's vehicle. It is a source-scope clarification only; physical calibration and closed-course trajectory validation remain outstanding.
