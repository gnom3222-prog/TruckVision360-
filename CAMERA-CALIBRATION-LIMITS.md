# Camera measurement: projective validity and limits

The browser camera workflow uses four manually selected corners of a known rectangular reference and four corners of the opening. It applies a planar homography. It is not a depth sensor, LiDAR scan, or calibrated photogrammetry system.

## Coordinate normalization and conditioning

Before solving the 8-parameter homography system, both source image points and destination reference points are translated to their centroid and scaled so their mean distance from the origin is approximately √2. The transform is solved in these normalized coordinates and then denormalized.

The implementation estimates the infinity-norm condition number of the normalized 8×8 linear system by solving for the inverse matrix. A non-finite estimate or a value above 1e7 rejects calibration. Values above 1e5 are treated as a warning: the provisional dimensions may be shown for diagnosis, but the measured gate width is not copied into the simulator settings. The user must enlarge the reference in the image, improve its orientation/placement, and calibrate again.

These thresholds are numerical fail-closed heuristics, not validated camera-accuracy limits. A low condition estimate only indicates that this particular linear system is not severely ill-conditioned; it does not validate lens calibration, coplanarity, corner selection, or the physical reference dimensions.

## Projective-horizon guard

For a homography with denominator

`w(x,y) = g x + k y + 1`

the denominator is affine over image coordinates. The measured opening is accepted only when all four corners have finite denominators, remain farther than a scale-relative numerical tolerance from zero, and have the same sign.

Because the selected opening must be a convex quadrilateral, equal non-zero signs at all four vertices mean the projective horizon does not cross its interior. Mixed signs or a near-zero corner cause a fail-closed error rather than returning potentially unbounded dimensions.

This guard detects one class of mathematically invalid extrapolation. It does not prove that the reference and opening are coplanar or that the camera intrinsics are calibrated.

## Measurement limitations

The reported 1σ value remains a first-order sensitivity estimate under independent coordinate-error assumptions. It does not include, among other things:

- lens distortion and rolling-shutter effects;
- camera motion between reference and opening selection;
- non-planar or non-coplanar surfaces;
- inaccurate reference dimensions or damaged reference edges beyond the entered uncertainty;
- glare, blur, occlusion, and ambiguous corners;
- systematic touch-coordinate or video-crop offsets.

On successful map registration, the local width sensitivity estimate is passed to the gate geometry as a separate full-width envelope of ±2σ. The planner narrows the modeled clear opening by that amount; this is only an approximate one-dimensional normal assumption, not a deterministic bound or validated 95% guarantee. It does not reduce or replace the manually entered general clearance reserve. The map center and gate heading are still entered manually, with separate per-axis position and angular uncertainty fields. Verify dimensions with a tape measure, independently establish the map anchor and heading, and use a conservative manually selected clearance reserve.

## iPhone field check

1. Open the HTTPS application in Safari and explicitly tap **Включить камеру**.
2. Deny permission once and confirm that a clear explanation appears and the simulator remains usable.
3. Grant permission, place the reference and opening in the same plane, and do not move the phone.
4. Measure the opening, then repeat after changing the phone angle and distance.
5. Compare every result with a tape measure; record the difference rather than treating the displayed 1σ as total accuracy.
6. Confirm that orientation changes, video-frame dimension changes, stopping the stream, or changing reference dimensions invalidate calibration.
7. Confirm that a projective-horizon error is shown as a failed measurement and does not overwrite the gate width.
8. Use a reference that occupies a substantial portion of the image. If the calibration conditioning warning appears, the provisional result must not be used; reposition the reference and repeat calibration.

No real-device iPhone test is implied by passing automated geometry tests.

## Camera provenance schema v2 — uncorrected optics are explicit

The browser-camera provenance now records the following fixed limitations for every gate and obstacle measurement:

- lensModuleIdentification = "unverified" — Safari's facingMode = environment confirms direction, not which physical iPhone lens module is active.
- opticalZoomVerification = "unverified" — the app does not claim that the main 1× lens is selected.
- lensDistortionCorrection = "not-applied" — radial/tangential lens distortion is not calibrated or corrected.
- rollingShutterCorrection = "not-applied" — rolling-shutter motion distortion is not corrected.
- intrinsicsCalibration = "not-calibrated" — camera focal length, principal point and intrinsics are not calibrated.

The measurement UI explicitly warns that the primary 1× lens is not confirmed, advises avoiding the 0.5× ultra-wide view, and requires independent tape/laser verification. This is an operator warning, not automatic lens detection. Do not infer a 1× lens from the reported environment facing mode.

The prior schema-v2 validators required these exact limitation fields and rejected raw deviceId/deviceLabel properties; only a boolean indicating whether a label existed was retained. Schema v2 is superseded by schema v3 below and is no longer accepted for new registration. Schema-version-1 records also remain unsupported because they do not contain the explicit optics limitation metadata.

These fields describe known omissions; they do not add lens distortion, rolling shutter, autofocus breathing, electronic stabilization crop, or intrinsics error to the numerical uncertainty envelope. The existing 1σ/±2σ screening remains incomplete with respect to those systematic effects.

PWA v271 uses camera-measure.js?v=20261130-9, truckvision.js?v=20261130-38 and Service Worker cache truckvision360-v271. No real iPhone Safari calibration or physical measurement is implied by automated tests.


## Camera provenance schema v3 — independent dimension cross-check

Every camera gate and obstacle series now requires an explicit operator checkbox confirming that the measured dimensions were independently checked with a tape measure or laser distance meter. The confirmation must remain checked throughout all three distinct frames. Each sample records `independentMeasurementConfirmed: true`; the provenance summary records `independentMeasurementVerification` with source `operator-checkbox`, method `tape-or-laser-cross-check`, and `visionVerified: false`.

The checkbox is an operator attestation only. The app does not read the tape/laser, compare its value with the camera result, or prove that the independent measurement was performed correctly. It is a fail-closed workflow gate that makes the required external check explicit; it does not turn the camera estimate into a calibrated measurement. Clearing the repeatability series or successfully registering a result resets the checkbox, so a later series needs a new confirmation.

Both gate and obstacle validators require provenance schema version 3, the independent-verification object, and confirmation on all three samples. Schema v2 records are not accepted for new registration because they do not include this independent-check attestation.

PWA v273 uses `camera-measure.js?v=20261130-11`, `truckvision.js?v=20261130-39`, and Service Worker cache `truckvision360-v273`. The camera module now rejects a completed three-frame gate or obstacle series if any individual sample lacks the independent tape/laser attestation; the main-app provenance validator independently checks both the series summary and every sample. No physical iPhone calibration, tape/laser comparison, or real-device Safari test is implied by automated tests.


## Per-frame independent cross-check enforcement — v273

The camera module performs a local fail-closed check immediately before gate or obstacle registration. All three recorded samples must have `independentMeasurementConfirmed === true`; otherwise no registration callback is invoked, the series is marked complete/invalid, and the operator must clear it and repeat all three captures. This complements (rather than replaces) the main application's schema-v3 provenance validation.

The checkbox remains an operator attestation. The app does not read the tape/laser or compare its value with the camera estimate. The test harness verifies rejection when one frozen frame is recorded without the attestation; it does not prove the physical measurement was performed correctly.
