# Volvo FH 4x2 official-source crosswalk — 2026-12-25

## Purpose

This note records a manufacturer-published reference variant for calibration intake. It is **not** a calibrated vehicle profile and must not be copied into runtime defaults or used to approve a manoeuvre.

## Source variant

Volvo Trucks STPI model-range sheet: **FH Gas powered 4x2 Tractor — Rear Air Suspension**, reference **FH 42T LA201 GBR**, dated **2026-09-25**.

Official PDF: https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42tla2_gbr_eng.pdf

The sheet gives the following chassis values:

| Dimension | WB 3700 | WB 3800 |
|---|---:|---:|
| Wheelbase (WB) | 3700 mm | 3800 mm |
| Overall chassis length (A) | 6080 mm | 6180 mm |
| Rear axle centre to back of cab (D) | 2643 mm | 2743 mm |
| Fifth-wheel position (F, EC Directive 96/53 reference) | 575 mm | 575 mm |
| Turning diameter, kerb-to-kerb | 13400 mm | 13700 mm |
| Turning diameter, wall-to-wall | 14700 mm | 15000 mm |

The same sheet notes a 2500 mm cab width and 3465 mm overall vehicle height for the depicted configuration, with cab-height changes depending on cab variant. These values are not universal FH dimensions.

Volvo's current public FH specifications also show multiple chassis heights and 4x2 rear-suspension variants (including RAD-L90, RAD-GR, RAD-G2 and RAD-G4). This reinforces that a model name and axle layout alone do not identify a unique geometry or suspension configuration.

Reference page: https://www.volvotrucks.be/nl-be/trucks/alle-modellen/volvo-fh/specifications.html

## Calibration handling rules

1. Treat every value above as a **source-specific reference**, not as a value measured on the user's tractor.
2. Do not select WB 3700 or WB 3800 by guess. Confirm the vehicle's chassis drawing / build specification / VIN-linked Volvo data.
3. Do not infer the fifth-wheel coordinate convention from the label alone. Record the drawing datum and transform it explicitly into TruckVision's vehicle coordinate frame.
4. Obtain the actual cab variant, cab width/overhang, mirror envelope, chassis height, wheelbase, rear axle position, fifth-wheel position and fifth-wheel height from the exact vehicle specification or direct measurement.
5. The manufacturer's theoretical turning diameter is a comparison reference, not a substitute for steering-angle calibration or articulated-trailer swept-path validation.
6. Keep independent trailer axle spacing 1–2 and 2–3, axle tracks, tyre-group widths, kingpin-to-bogie distance, front overhang and all uncertainty bounds separately sourced.
7. Do not treat a declared fixed-bogie / self-steering / lift-axle configuration as proof of the installed trailer's configuration or its dynamics.
8. Until each required parameter has SI units, a positive uncertainty bound, method, evidence reference, coordinate frame, timestamp and independent review, provenance and safety approval remain false and the planner must remain fail-closed.

## Required evidence before a vehicle profile can be accepted

- Exact tractor model/year, chassis code, wheelbase and cab variant.
- Manufacturer chassis drawing or VIN-specific build sheet.
- Fifth-wheel position and height with stated datum.
- Cab and mirror outermost dimensions.
- Actual trailer manufacturer/model and tridem configuration.
- Separate axle spacings, tracks, tyre dimensions and suspension/steering/lift states.
- Repeatable site measurements and independent review.
- Closed-course forward and reverse trajectory observations for model comparison.

## Safety boundary

This document adds no vehicle parameters to the application, changes no planner behavior, and does not establish a safe clearance or manoeuvre recommendation. Manufacturer reference dimensions are not user-specific measurements. No changes to `voice.js` or the voice assistant.
