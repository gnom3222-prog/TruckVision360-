# TruckVision 360 validation follow-up — 2026-12-31

Status: repository and CI checkpoint only. This document does not approve the planner for operational manoeuvring.

## Mainline inspected

- Main HEAD: `1f6799ce0beff4029ab5249375c9abdc1d4e782d`
- Previous relevant planner test commit: `0cc8f248f6c3e8b9fb59549f2ebf6c8fe7b90861`
- Current head change: `tests/articulated-planner.test.js` adds a synthetic regression asserting that the trailer rear envelope increases the configured articulated swept-displacement rate when it is the limiting envelope.
- The preceding per-axle regression checks the three geometric trailer axle clearances independently across an integrated route segment.

## CI evidence

For main HEAD `1f6799ce0beff4029ab5249375c9abdc1d4e782d`, GitHub Actions push runs completed successfully:

- TruckVision 360 checks: run 2016, conclusion `success`.
- Vehicle physics tests: run 2462, conclusion `success`.

For commit `0cc8f248f6c3e8b9fb59549f2ebf6c8fe7b90861`, the corresponding push runs also completed successfully:

- TruckVision 360 checks: run 2012, conclusion `success`.
- Vehicle physics tests: run 2458, conclusion `success`.

These runs validate the repository's automated checks for the committed tests; they are not physical validation.

## Current model boundary

The planner still uses the explicitly identified `equivalent-single-axle-low-speed-kinematic` trailer yaw model. The three axle locations are separately represented for geometry and clearance diagnostics, but are not independent dynamic yaw/tyre-force models.

Not modelled as validated physical behaviour: self-steering axle dynamics, lift-axle state, tyre scrub and deformation, tyre-road forces, suspension/load transfer, and vehicle-specific measured geometry. The swept-envelope diagnostics depend on configured geometry, obstacle coverage, route-state/control metadata, uncertainty inputs and the validity of the kinematic displacement-rate assumptions. They are not a continuous collision proof for arbitrary motion.

No vehicle-specific Volvo FH 4×2 / semi-trailer calibration or closed-course comparison is claimed. Operational/safety-grade recommendations must remain blocked until the required measurements, provenance, uncertainty and physical validation are supplied.

## iPhone Safari / Home Screen PWA camera risks

Public WebKit reports remain relevant:

- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237), reported 2026-10-12: Home Screen web-app camera/microphone permission can be requested again after each cold launch. Comment 4 dated 2026-12-30 also reports a related Motion/Orientation permission issue and references #337957.
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895), reported 2026-11-23: after an in-app link sheet is opened and dismissed in a Home Screen web app, a subsequent `getUserMedia({video:true})` can reject with `NotAllowedError` without showing a prompt.

Application safeguards should continue to require an explicit user gesture, inspect the actual stream and fresh frames, stop/invalidate measurements on track interruption, and fail closed when capture or calibration is unavailable. These safeguards cannot repair a WebKit permission defect or substitute for tests on the target iPhone/iOS version.

## Next validation work

1. Run the existing application on the target iPhone in both Safari-tab and installed Home Screen PWA modes; record iOS version, permission sequence, stream start/resume, frame freshness, track mute/end, orientation changes, and recovery after app suspension.
2. Survey the actual tractor and trailer: fifth-wheel/kingpin datum, cab and mirror envelopes, tractor wheelbase/tracks, all three axle centres and track widths, tyre dimensions, rear overhang, auxiliary protrusions, ride height and lift-axle configuration. Record independent measurements and non-zero uncertainty.
3. Compare predicted forward and reverse paths with repeated low-speed closed-course measurements and a qualified spotter. Predeclare residual and minimum-clearance tolerances.
4. Only after these inputs exist, evaluate candidate start side/gear/steering recommendations and verify that uncertainty scenarios do not reverse the preferred candidate.

## Change boundary

Documentation only. No runtime physics, planner, camera, PWA, `voice.js`, or voice-assistant code is changed by this checkpoint.
