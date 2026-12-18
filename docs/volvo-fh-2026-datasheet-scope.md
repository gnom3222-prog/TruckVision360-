# Volvo FH 4x2T 2026 datasheet — applicability limits for calibration

## Source identity

Volvo Trucks, **FH 4x2T air-suspension tractor, model code FH 42T 3A**.
Document reference: **FH 42T 3A01 DEU 2026-09-25 GER**.
Official PDF: https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42t3a_deu_ger.pdf

This is a manufacturer source for a defined FH 42T 3A configuration family. It is not proof of the dimensions or equipment of an arbitrary Volvo FH, a particular VIN, or the user's tractor.

## Values explicitly shown in the source

The first page lists these wheelbase variants and related chassis dimensions (all millimetres):

| WB | A — overall chassis length | D — rear axle to cab rear | N — rear overhang min/max | F — fifth-wheel dimension |
|---:|---:|---:|---:|---:|
| 3500 | 5880 | 2443 | 825 / 1015 | 375 |
| 3600 | 5980 | 2543 | 825 / 1015 | 375 |
| 3700 | 6080 | 2643 | 825 / 1015 | 375 |
| 3800 | 6180 | 2743 | 825 / 1015 | 375 |

The same page states that the dimensions refer to an unladen vehicle, liftable axle(s) lowered, chassis height CHH-HIGH, and specified 315/80R22.5 front and drive-axle tyres. It gives a ±10 mm height tolerance for air suspension and warns that the drawing must **not** be used for body-builder calculations; the applicable chassis drawing is available through Volvo Bodybuilder Instructions.

## Consequences for TruckVision 360

1. The current model's nominal `wheelbase: 3.80 m` is only one of the four listed variants. Do not treat it as a universal FH 4x2 value.
2. The source's `F = 375 mm` is labelled a fifth-wheel dimension. Do not copy it into `hitchOffset` or `kingpinAxles` until the exact datum points and sign convention in the applicable chassis drawing are confirmed against the physics model's definitions.
3. The source does not establish trailer kingpin-to-front distance, trailer axle-group position, tridem axle spacings, tyre group widths, mirror envelope, cab swept envelope, loaded ride height, suspension travel, or the dimensions of the user's semi-trailer.
4. The table must be used only as a **variant-screening reference**. A calibration record for a real vehicle still needs the VIN/build specification or matching Volvo chassis drawing, measured reference points, method, instrument uncertainty, coordinate frame, and independent review.
5. If the selected wheelbase or fifth-wheel datum cannot be matched to the actual vehicle, keep the corresponding geometry unverified and block safety-related clearance approval and manoeuvre recommendations.

## Required follow-up evidence

- Identify the tractor's exact FH generation, chassis/model code, wheelbase, cab and suspension configuration from its build data or VIN-specific documentation.
- Obtain the matching Volvo Bodybuilder Instructions chassis drawing and verify the definition of the fifth-wheel dimension.
- Measure the actual rear-axle centre to fifth-wheel pivot and all model reference points on the tractor.
- Calibrate the trailer independently: kingpin to front face, kingpin to each of the three axle centres, axle 1–2 and 2–3 spacing, track/tire geometry, body width/length, and rear overhang.
- Record loaded/unloaded state and suspension/ride-height state for every vertical measurement.

## Engineering boundary

The low-speed kinematic articulated-vehicle model is useful for computationally inexpensive path prediction, but it does not by itself model tyre slip, suspension compliance, load transfer, or all three trailer axle contact effects. Published work on tractor–semitrailer kinematics explicitly calls for validation before confident controller use: https://pure.tue.nl/ws/portalfiles/portal/212919196/1361880_KinematicVehicleModel.pdf

This document records source applicability and calibration requirements. It does not certify the physical model, collision avoidance, or real-world manoeuvre safety.


## Cross-document guard: do not mix FH 42T 3A and FH 42T LA201

A separate official Volvo model-range sheet was rechecked on 2026-12-18:

- **FH 42T LA201**, rear air suspension, document reference **FH 42T LA201 GBR 2026-09-25 ENG**: https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42tla2_gbr_eng.pdf
- Its first-page table lists WB 3700 / 3800 mm, chassis length 6080 / 6180 mm, rear-axle-to-cab-rear dimension D 2643 / 2743 mm, and **F = 575 mm**.
- The document labels F as the fifth-wheel position under EC Directive 96/53. It also specifies CHH-MED for the shown chassis dimensions and gives tyre assumptions and theoretical turning diameters.

This is **not** the FH 42T 3A source identified above (FH 42T 3A01 DEU 2026-09-25 GER), whose table lists **F = 375 mm**. The different model-code/document identity and different F value are a concrete reason not to merge values from similarly named FH 4x2 sheets into one generic profile. Do not select either F value from axle configuration alone. Require a matching model code, market/build specification, chassis drawing and datum definition for the actual tractor.

The 575 mm and 375 mm figures are source-labelled fifth-wheel dimensions, not automatically interchangeable with TruckVision's `hitchOffset`, `kingpinAxles`, or rear-axle-to-kingpin parameter. Keep all those mappings unverified until the drawing's reference points, sign convention and measurement datum have been matched to the code's coordinate frame.

This comparison is a document-applicability check only. It does not identify the user's VIN/configuration, validate a trailer, or authorize planner geometry.
