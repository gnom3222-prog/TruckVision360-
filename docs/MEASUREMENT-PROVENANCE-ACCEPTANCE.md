# Measurement provenance and field-acceptance checklist

This document defines the evidence required before operator-entered or camera-derived dimensions may be described as measured inputs for a specific Volvo FH 4×2 and three-axle semi-trailer. It is a data-quality procedure, not a vehicle specification, calibration certificate, or safety approval.

## 1. Non-negotiable data rules

- Keep an unknown value unknown. Do not substitute a nominal/demo default, zero uncertainty, or a value copied from another vehicle.
- Store units with every value and uncertainty. Use SI units internally; retain the original reading and unit in the record.
- Distinguish **operator supplied**, **camera estimated**, **tape/laser measured**, **manufacturer documented**, and **independently verified** values. A source label alone does not prove correctness.
- Record a positive bounded uncertainty for every dimension used by clearance calculations. If a defensible bound is unavailable, the dimension is unverified and the affected clearance result must remain incomplete.
- Preserve the measurement record and its revision with the scenario. Editing a dimension, its uncertainty, its reference frame, or its source invalidates dependent calibration and route assessments.
- Never mark `measurementProvenanceVerified` or `safetyApproval` true merely because a value is present, repeated, or accepted by a form.

## 2. Required record for each measurement

Record all of the following:

| Field | Required content |
|---|---|
| Identifier | Stable name, vehicle part / obstacle part, and axle or side where applicable |
| Value | Numeric value and explicit unit |
| Uncertainty | Positive bounded uncertainty, method used to establish it, and confidence convention |
| Method | Tape, laser distance meter, manufacturer drawing, camera estimate, or other named method |
| Instrument | Manufacturer/model and serial or asset identifier where available |
| Instrument status | Calibration / verification date and known limitations; otherwise mark unknown |
| Repeats | Individual readings, not only their average; explain rejected readings |
| Reference | Physical endpoints, measurement plane, coordinate frame, and datum |
| Conditions | Date, operator, surface/vehicle loading and suspension state, camera pose where relevant |
| Evidence | Photo, drawing revision, instrument record, or other traceable evidence |
| Review | Independent checker, date, and discrepancy disposition; otherwise unreviewed |

Do not infer uncertainty from the number of decimal places displayed by an instrument or camera.

## 3. Vehicle geometry inventory

### Tractor

Measure and record at minimum:

- wheelbase and steering geometry / steering track;
- front and rear axle reference locations and tyre-group widths;
- fifth-wheel / saddle position and height relative to the tractor datum;
- cab body envelope, mirrors, and other protrusions;
- vertical profiles and suspension travel needed by any body-mounted envelope.

### Coupling and semi-trailer

Record the coupling reference, kingpin location and offsets, trailer datum, body envelope, and the distance from kingpin/reference to each axle.

For the tridem, measure independently:

- axle spacing 1–2;
- axle spacing 2–3;
- track for axle 1, axle 2, and axle 3;
- tyre-group width for each axle;
- left and right suspension-support travel for each of the three axles, with the measurement convention and operating/load condition.

Do not copy one spacing, track, tyre width, or support-travel value to all three axles and call them independent measurements. If a shared value is deliberately used as an approximation, label it shared and keep the affected result preliminary.

### Gate and site

Record opening width and height, jamb positions, lintel span/thickness/depth, floor datum and slope, wall/door recess depth, and every protruding obstacle that can intersect the tractor, trailer, mirrors, wheels, or upper envelopes. Measure the obstacle's full 3D extent where the planner requires it; a single front-face width is not a depth measurement.

## 4. iPhone camera measurement procedure

1. Use a secure HTTPS origin and a user-initiated camera action. Explain the requested permission before the browser prompt; do not request camera access on page load.
2. Record iPhone model, iOS version, browser/version, selected camera facing mode, reported track settings, zoom, and any available lens information. A reported rear camera does not prove that the physical 1× lens is active.
3. Keep the reference and target measurement points in the same plane for a planar homography. If they are on different planes or depths, do not treat the result as a valid direct dimension.
4. Capture at least three separately acquired measurements. Store each reading and calibration result; do not retain only the mean.
5. Compare against an independent tape or laser measurement made using clearly identified endpoints. Record the discrepancy and the acceptance tolerance before reviewing the result.
6. Repeat calibration after camera stream interruption, page backgrounding, device-orientation change, camera/zoom change, or any movement that changes camera pose.
7. Reject the measurement if reference points are occluded, the target plane is ambiguous, focus/motion blur prevents reliable point selection, repeats exceed the declared tolerance, or the independent check is absent.

Camera permission is not measurement permission: the user must separately confirm the intended camera, reference plane, points, and physical measurement procedure.

## 5. Acceptance states

Use explicit states; do not collapse them into a single green status:

- **unknown** — required value or uncertainty absent;
- **operator-bounded-not-verified** — value and bound entered, provenance not independently checked;
- **camera-estimated-not-verified** — camera result exists but independent physical comparison is incomplete;
- **measured-awaiting-review** — traceable physical readings exist, independent review pending;
- **verified-input** — record, method, positive uncertainty bound, evidence, and independent review have all been checked for the stated use;
- **rejected** — contradictory, out-of-tolerance, stale, or invalidated evidence.

A verified input is not a safety approval. The route and clearance analysis must still report its own coverage, limitations, and result. If any geometry required for a specific clearance is unknown, stale, or rejected, that clearance must remain incomplete and any dependent automatic simulation gate must fail closed.

## 6. Route-validation evidence

For each closed-site validation run, preserve:

- exact application commit and configuration revision;
- measured vehicle / trailer record revision;
- obstacle and gate measurement record revision;
- route direction, initial tractor and trailer pose, and steering/gear sequence;
- predicted swept clearance by vehicle part and wheel group;
- minimum measured clearance and the independent method used to obtain it;
- observed articulation, wheel paths, and any deviation from the predicted path;
- operator, spotter, site conditions, stop events, and discrepancy disposition.

Test forward and reverse approaches separately. Include the cab, mirrors, tractor body, coupling, trailer body, each axle/tyre group, and overhead envelopes. A finite set of successful runs does not prove collision-free motion for all poses between integration samples or all operating conditions.

## 7. Release boundary

Do not use the words *safe*, *certified*, or *guaranteed* based only on software tests, camera permission, a stable sampled recommendation, or a completed measurement form. Practical use requires independent engineering review and controlled physical validation on a closed site with a spotter. This checklist does not authorize autonomous vehicle control.
