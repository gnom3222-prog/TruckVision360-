# TruckVision 360 — repository audit, 2026-12-31 19:43 UTC+1

## Repository checkpoint

- Default branch: `main`
- Verified main HEAD: `1f6799ce0beff4029ab5249375c9abdc1d4e782d`
- Previous commits include `0cc8f248f6c3e8b9fb59549f2ebf6c8fe7b90861` (per-axle geometric clearance regression) and `17eb746c3ba591cb217411303daee3b68b38b6bf` (iOS/PWA permission findings).
- PR #238 remains open and draft; its head is `69ac5fe67d3a8e1e8f644e6386bca03822bd061f`. It is based on the current main commit and adds documentation only. Do not treat it as a runtime fix.

## Mainline CI evidence

For main HEAD `1f6799ce0beff4029ab5249375c9abdc1d4e782d`, GitHub Actions push runs completed successfully:

- TruckVision 360 checks: run 2016, conclusion `success`.
- Vehicle physics tests: run 2462, conclusion `success`.

The workflow runs `node --test tests/*.test.js` and performs JavaScript syntax checks. Successful CI validates automated software tests only, not physical accuracy or real-world collision safety.

## Physics-model boundary confirmed in source

The current trailer yaw model is explicitly named `equivalent-single-axle-low-speed-kinematic`.

- Three trailer axle centres are represented as separate geometric/collision locations.
- Trailer yaw uses one equivalent no-slip axle constraint at the kingpin-to-axle reference distance.
- Independent axle yaw constraints, self-steering axle dynamics, lift-axle state, tyre deformation/scrub forces, tyre-road contact forces, suspension and load transfer are not solved.
- The model metadata itself states `safetyGradeEligible: false`.
- Geometry validation requires independently supplied nominal values and positive uncertainty bounds for axle spacings 1–2 and 2–3. Defaults or declared configuration labels are not evidence of physical calibration.

The latest rear-overhang regression and the preceding per-axle clearance regression are synthetic mathematical tests. They do not establish continuous collision safety, vehicle-specific dimensions, or operational suitability.

## Camera implementation confirmed in source

The current camera module:

- Calls `getUserMedia` only from the explicit camera-start action.
- Requires a secure context and requests `facingMode: { exact: 'environment' }`; it does not silently substitute the front camera.
- Requires the frame-freshness monitor and blocks capture when fresh-frame evidence is unavailable.
- Stops and invalidates calibration/repeatability state on track mute/end, page hidden, or pagehide.
- On `NotAllowedError` in standalone mode, tells the operator to force-quit/relaunch the Home Screen app or use the Safari tab as a diagnostic path; this is not represented as a guaranteed workaround.

The camera measurement flow also requires operator confirmation of independent tape/laser measurements and coplanarity. Such confirmation is an operator assertion, not an automatic optical verification.

## Current public WebKit findings

Checked 2026-12-31:

- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237) remains NEW. Its page records comments on 2026-12-25, 2026-12-28 and 2026-12-30 about Home Screen web-app camera/microphone permission prompts recurring on cold launches.
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895) remains NEW; the page reports a Home Screen PWA camera request failing with `NotAllowedError` after an in-app link sheet is dismissed. Its latest displayed modification is 2026-11-30.
- Apple lists Safari 27.3 as released 2026-12-14 and Safari 27.4 Beta as released 2026-12-15. These release notes do not establish that the two reported Home Screen PWA defects are fixed.

## Remaining work / blockers

1. Obtain actual, traceable measurements for the target Volvo FH 4×2 and the specific three-axle semi-trailer, including fifth-wheel datum, axle centres/tracks, tyres, mirrors, body overhangs, lift-axle state and uncertainty.
2. Compare predicted forward/reverse paths against repeated low-speed closed-course observations with a qualified spotter and predeclared tolerances.
3. Validate that left/right start-side recommendations remain stable across uncertainty scenarios; block the recommendation if ranking changes or mandatory geometry is missing.
4. Test Safari-tab and installed Home Screen PWA on the target iPhone/iOS build, including permission prompts, relaunch, link-sheet recovery, track mute/end, fresh-frame timeout and orientation/visual viewport changes.
5. Keep operational/safety-grade recommendations disabled until physical validation is complete.

## Change boundary

Documentation only. No runtime source, physics, planner, camera, PWA, `voice.js`, or voice-assistant code is modified by this checkpoint.
