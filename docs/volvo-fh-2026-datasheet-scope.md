## Volvo FH 42T 3A — official chassis reference (configuration-scoped)

Source: Volvo Trucks, *FH D13 4x2 tractor, rear air — FH 42T 3A*, reference **FH 42T 3A01 8NE 2026-09-24 ENGVT**, page 1:
https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42t3a_8ne_engvt.pdf

The sheet lists four wheelbase variants. Values below are in millimetres and are reference data for this model-range sheet only; they are not a measured specification for a particular VIN or tractor.

| Dimension | Meaning in Volvo sheet | WB 3500 | WB 3600 | WB 3700 | WB 3800 |
|---|---|---:|---:|---:|---:|
| WB | Front-to-rear axle wheelbase | 3500 | 3600 | 3700 | 3800 |
| A | Overall chassis length | 5880 | 5980 | 6080 | 6180 |
| D | Rear-axle centre to back of cab | 2443 | 2543 | 2643 | 2743 |
| N | Rear overhang, minimum | 825 | 825 | 825 | 825 |
| N | Rear overhang, maximum | 1015 | 1015 | 1015 | 1015 |
| F | Fifth-wheel position, identified by Volvo as EC Directive 96/53 dimension | 375 | 375 | 375 | 375 |

The same sheet states that the dimensions are for an unladen chassis, CHH-HIGH, with any liftable/tag axle lowered; the stated height tolerance is ±10 mm for air suspension (±20 mm for leaf suspension). It lists 315/80R22.5 tyres on the front and drive axles. Turning diameters are theoretical. Volvo explicitly says not to use this drawing for bodybuilding and directs bodybuilders to the Bodybuilder Instructions and chassis assembly drawing FH42T3A.

**Modelling restriction:** do not map Volvo's F = 375 mm directly to TruckVision's `hitchOffset`, fifth-wheel-to-rear-axle offset, kingpin-to-axle distance, or any other parameter until the exact datum points, sign convention, and measurement direction are verified against the chassis assembly drawing and the actual vehicle. Likewise, A/D/N are not substitutes for cab, chassis, coupling, or swept-envelope contours. This sheet does not specify the user's trailer, kingpin-to-front distance, tridem axle spacings, tyre envelope, loading state, suspension travel, cab option, frame height, or installed fifth-wheel position.

## Independent 2026 reference configuration — Euro NCAP (not a calibration source)

Euro NCAP's published 2026 Volvo FH 4x2 tractor-unit assessment identifies the tested chassis as medium height (933 mm) with a 3800 mm wheelbase and a **three-axle curtainsider** trailer. Source: https://commercial-vehicles.euroncap.com/assessments/volvo/fh/h050/ (assessment page; accessed 2026-12-20).

Use this only as an independent example that a 3800 mm FH 4x2 / three-axle trailer combination has been assessed. It is not evidence that the user's tractor, trailer, loading state, axle spacings, tyre envelope, fifth-wheel datum, or steering configuration match the Euro NCAP test vehicle. The assessment does not provide the complete dimensional dataset required by TruckVision's articulated swept-envelope model. Do not copy its 3800 mm wheelbase into a vehicle profile without matching the actual build identity and chassis evidence. No planner eligibility or safety approval follows from this reference.


## Independent 2026 FH 4x2T model-range cross-check — gas-powered variant

A separate Volvo Trucks model-range sheet is published for **FH Gas powered 4x2 Tractor, rear air suspension, FH 42T LA2** (document reference FH 42T LA201 NLD, 2026-09-24):
https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42tla2_gbr_eng.pdf

That configuration sheet lists wheelbases of 3700 and 3800 mm, overall chassis lengths of 6080 and 6180 mm, rear-axle-centre-to-cab-rear dimensions of 2643 and 2743 mm, and a fifth-wheel position reference F = 575 mm. It also shows a 3463 mm overall height and 2500 mm cab width for the depicted configuration. These values belong to the gas-powered FH 42T LA2 source variant and must not be mixed into the FH 42T 3A diesel reference table above.

This cross-check reinforces the calibration rule: a shared model name and 4x2 axle layout do not identify the exact chassis, cab, suspension, coupling or installed fifth-wheel datum. Do not copy the LA2 values into runtime parameters or infer the user's VIN-specific geometry from this sheet. Confirm the vehicle's build identity and actual datum-to-datum dimensions before any parameter is marked measured. The manufacturer's model-range drawing is a reference, not a bodybuilder drawing or physical measurement; it does not supply the semi-trailer's kingpin-to-axle dimensions, three adjacent axle spacings, tyre envelope, loaded suspension state, or actual mirror envelope.


## Theoretical turning-diameter cross-check — FH 42T LA2 gas-powered variant only

The same Volvo FH 42T LA2 model-range sheet (reference **FH 42T LA201 ENG**, dated 2026-09-25) publishes the following theoretical turning diameters:

| Wheelbase | Kerb-to-kerb turning circle diameter | Wall-to-wall turning circle diameter |
|---:|---:|---:|
| 3700 mm | 13400 mm | 14700 mm |
| 3800 mm | 13700 mm | 15000 mm |

Volvo labels these diameters as **theoretically calculated** and states that the dimensions are for an **unladen chassis**. They are therefore a configuration-scoped reference for a coarse plausibility comparison only. They are not measured turning tests, do not describe the articulated tractor–semi-trailer swept envelope, and do not validate reverse manoeuvres, trailer off-tracking, articulation limits, obstacle clearance, or any safety margin. Do not use these values as a runtime turning-radius constant or as a pass/fail safety threshold.

For a meaningful vehicle-specific comparison, first confirm that the actual FH variant, wheelbase, cab, tyres, suspension, steering stops, fifth-wheel position and load state match the source sheet; then compare like-for-like tractor-only low-speed turning tests with documented measurement method and uncertainty. Trailer swept-path validation remains a separate test using the measured kingpin-to-axle and tridem geometry.

Source: Volvo Trucks, [FH Gas powered 4x2 Tractor, rear air — FH 42T LA2](https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42tla2_gbr_eng.pdf), page 1, reference FH 42T LA201 ENG, 2026-09-25.
