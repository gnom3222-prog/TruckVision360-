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


## Cross-check: separate FH 42T LA201 source variant (2026-09-25)

A second Volvo Trucks model-range sheet is available for **FH 42T LA201** (document reference FH 42T LA201 GBR, 2026-09-25 ENG):
https://stpi.it.volvo.com/STPIFiles/Volvo/ModelRange/fh42tla2_gbr_eng.pdf

For the WB 3700 and WB 3800 variants, this separate sheet lists:

| Dimension | Meaning in this sheet | WB 3700 | WB 3800 |
|---|---|---:|---:|
| WB | Wheelbase | 3700 mm | 3800 mm |
| A | Overall chassis length | 6080 mm | 6180 mm |
| D | Rear-axle centre to back of cab | 2643 mm | 2743 mm |
| F | Fifth-wheel position (Volvo's stated EC Directive 96/53 dimension) | 575 mm | 575 mm |

This is **not the same model-range identifier** as FH 42T 3A01 8NE. In particular, the F values differ (575 mm versus 375 mm in the other sheet). Do not average, substitute, or reinterpret these values. The difference demonstrates why a model-family label and wheelbase alone are insufficient to select a fifth-wheel datum. Confirm the exact chassis variant, drawing revision, dimension endpoints, reference axle centre, and installed fifth-wheel position on the actual tractor before assigning any TruckVision parameter. Neither source establishes the user's vehicle configuration.

The 2026-09-25 sheet also states that its dimensions are for an unladen chassis and gives theoretical turning diameters; it directs bodybuilders to the relevant FH42TLA2 chassis assembly drawing. No parameter defaults, calibration provenance, planner eligibility, or safety approval are changed by this cross-check.
