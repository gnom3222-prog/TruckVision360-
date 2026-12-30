# iPhone Home Screen PWA camera permission regression — 2026-12-27

## Purpose

Record two current WebKit permission behaviours that must be checked separately from camera geometry accuracy. This is a QA note, not a workaround and not a claim that every iPhone/iOS build reproduces either issue.

## Current application safeguards

The current `camera-measure.js` implementation:

- calls `getUserMedia()` only from the explicit **Включить камеру** button;
- requests video only, preferring the rear camera;
- stops the stream and invalidates calibration when the page becomes hidden or receives `pagehide`;
- does not automatically retry after `NotAllowedError`;
- explains a user-directed recovery path when a standalone Home Screen app is denied without showing a permission prompt.

The current main-branch UI/source files contain no `target="_blank"` anchors or `window.open()` calls. Therefore the in-app link-sheet scenario below is a platform regression case to retain if external-link navigation is later introduced; it is not evidence that the present UI triggers it.

## WebKit reports to track

1. [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237): Home Screen web apps may ask for camera/microphone permission again after each cold launch, even after a previous grant. The report includes a 2026-12-25 confirmation on iOS 26.
2. [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895): a Home Screen web app may reject a later `getUserMedia({video:true})` with `NotAllowedError` and no prompt after an external `target="_blank"` link sheet is opened and dismissed. The report records reproduction on iPhone 15 Pro Max / iOS 27.2.1 in November 2026.

These are browser/platform behaviours. JavaScript must not attempt to bypass the permission model or repeatedly prompt without a user gesture.

## Manual test matrix

Run on the actual target iPhone, with the exact iOS build recorded.

### A. Safari tab baseline

1. Open the production HTTPS URL in Safari.
2. Tap **Включить камеру** and grant camera access.
3. Confirm that the rear-camera video is live and the fresh-frame indicator advances.
4. Calibrate against a measured reference; record the reference dimensions and repeatability.
5. Stop the camera, navigate away and return, then explicitly tap **Включить камеру** again.
6. Record whether Safari prompts again, rejects, or resumes normally.

### B. Home Screen standalone cold launch

1. Add the HTTPS site to the Home Screen using Safari's **Add to Home Screen** flow with **Open as Web App** enabled.
2. Launch the standalone app and explicitly tap **Включить камеру**.
3. Grant access if prompted; verify live frames and calibration.
4. Stop the camera, force-quit the app from the App Switcher, then relaunch it.
5. Tap **Включить камеру** again and record whether a prompt appears, whether a stream is returned, and whether the app displays a clear diagnostic.
6. Confirm that no automatic retry occurs and that no previous calibration can be reused.

### C. External link-sheet regression (only if an external new-window link is added)

1. Grant camera or microphone access in a standalone Home Screen app.
2. Open an external link that uses a new-window/in-app-sheet presentation and dismiss the sheet.
3. Tap **Включить камеру** once.
4. Record whether the browser prompts or returns `NotAllowedError` without a prompt.
5. Confirm the app remains fail-closed: no stale frame, no measurement, no route clearance approval.
6. Use the user-directed recovery guidance; do not loop permission requests.

## Acceptance criteria

- Permission requests originate only from an explicit user action.
- A denied or silently rejected request leaves no active stream and cannot reuse old calibration.
- A hidden/backgrounded page releases camera tracks and invalidates calibration.
- Every successful measurement uses a fresh frame from the current stream and current calibration.
- Safari and standalone PWA results are recorded separately.
- A manual iPhone pass is not inferred from Node.js/GitHub Actions tests.
- This QA note does not validate camera scale accuracy, obstacle detection, vehicle geometry, or manoeuvre safety.

## Reporting template

Record: device model; iOS build; Safari version; Safari tab or standalone PWA; permission prompt shown (yes/no); `getUserMedia` result/error; track state; frame freshness; calibration state; recovery result; screenshots/log references.

Do not report a pass when the physical-device test was not performed.


## Safari 27.3 release-note cross-check — 2026-12-27

Apple's Safari 27.3 release notes list several WebRTC fixes (released 2026-12-14), including capture-constraint handling and `ImageCapture.takePhoto()` recovery. They do not identify WebKit #327237 or #332895 as resolved. Do not infer that either Home Screen permission regression is fixed merely because Safari 27.3 shipped.

- [Safari 27.3 release notes](https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes) — released 2026-12-14.
- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237) — still has a user confirmation dated 2026-12-25 in the public report.
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895) — public report remains NEW (last modified 2026-11-30); its reported trigger is opening and dismissing an external in-app link sheet.

This cross-check is based on public release notes and bug-report history, not a physical-device test. The acceptance matrix above remains mandatory on the target iPhone and exact iOS build.


## WebKit status refresh — 2026-12-28

A fresh public Bugzilla check on 2026-12-28 confirms that both reports remain **NEW**:

- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237): a new comment dated 2026-12-28 09:00 PST reports microphone permission being requested again after every cold relaunch of a Home Screen web app (iPhone 15, iOS 27.0.1). The earlier camera cold-launch reports remain in the issue. This is additional evidence of the platform permission lifecycle problem, not a TruckVision-specific reproduction.
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895): still NEW, with the documented external in-app link-sheet trigger and silent `NotAllowedError` on a subsequent camera request. The public page's last-modified date remains 2026-11-30; no fix is recorded there.

### TruckVision source audit on 2026-12-28

The current `main` versions of `index.html` and `camera-measure.js` were fetched directly from GitHub. The HTML contains no anchors with a `target` attribute and no `window.open()` call was found. The camera module contains one `getUserMedia()` acquisition call and explicit `NotAllowedError` handling. This source inspection does not prove runtime permission behaviour on iPhone.

### Updated acceptance note

Do not treat the Home Screen PWA permission prompt as persistent across launches. Do not add a new-window external-link flow to the camera workflow. A failed request must remain user-visible and fail closed; a new request is allowed only after a new explicit user action. Keep Safari-tab and standalone-PWA results separate in the physical-device test log.

No platform workaround, permission bypass, camera accuracy claim, or physical-device pass is asserted by this update.


## WebKit status refresh — 2026-12-30

A direct public Bugzilla re-check on 2026-12-30 confirms that both reports remain **NEW**; no resolution is recorded.

- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237): the report was modified 2026-12-28 09:00 PST. Its newest comment describes repeated microphone permission prompts after every cold relaunch on iPhone 15 / iOS 27.0.1. The earlier camera cold-launch reports remain in the same issue. This is a platform report, not a TruckVision-specific device test.
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895): the report remains **NEW**, last modified 2026-11-30 21:43 PST. It documents a silent `NotAllowedError` after opening and dismissing a `target="_blank"` in-app link sheet in a Home Screen web app. Its technical explanation is explicitly labelled static analysis and is not confirmed on device; do not treat that proposed internal cause as established fact.

### Operational consequence for TruckVision

Keep the camera workflow free of external new-window link sheets while a standalone capture session is in use. If a future feature introduces external links, stop tracks and invalidate the current measurement session before navigation, and require a fresh explicit user action before another camera request. A silent denial must remain a visible failure state; do not loop retries or claim that JavaScript can repair the browser's permission-dialog state.

### Validation boundary

This update is based on the public Bugzilla pages checked on 2026-12-30. It is not a physical iPhone test, does not demonstrate that the current app reproduces either issue, and does not validate camera measurement accuracy or vehicle manoeuvre safety.


## Additional WebKit permission surface — 2026-12-30

A public Bugzilla update on 2026-12-30 records a related report, [WebKit #337957](https://bugs.webkit.org/show_bug.cgi?id=337957), for Motion and Orientation permission in Home Screen web apps on iOS 27.2. The report was filed after reproducing the same class of repeated permission prompt behaviour for DeviceMotionEvent / DeviceOrientationEvent. This is a separate permission surface from camera capture; it does not establish that TruckVision currently requests motion/orientation permission or that the camera workflow is affected by this report.

### TruckVision implication

- Do not add device-motion or device-orientation permission requests as an implicit camera startup side effect.
- If a future feature needs device orientation, request it only after a separate explicit user action and handle denial as a non-fatal unavailable capability.
- Do not use motion/orientation permission state as evidence that camera capture or geometric measurement is valid.
- Keep camera permission, fresh-frame validation, calibration validity, and any future motion/orientation permission as independent states.

### Validation boundary

This note reflects the public WebKit issue update visible on 2026-12-30. It is not a TruckVision-specific reproduction, not an iPhone acceptance pass, and not a camera measurement accuracy or vehicle safety validation.


## WebKit #337957 — issue details and current status (checked 2026-12-30)

The public report [WebKit #337957](https://bugs.webkit.org/show_bug.cgi?id=337957) was filed on 2026-12-30 06:06 PST and is marked **NEW**. It reports that a Home Screen web app's Motion & Orientation grant may last only for the current launch: after force-quitting and relaunching, motion/orientation events stop and another user-gesture permission request prompts again. The reporter records an iPhone 14 running iOS 27.2. This is a separate WebKit permission issue; it is not evidence of a camera permission failure in TruckVision.

### Regression-test boundary

- Keep Motion/Orientation optional and independent of camera capture.
- Do not request it during camera startup or calibration.
- If a future feature uses device attitude, gate it behind its own explicit control and show an unavailable state when permission or events are absent.
- Do not infer persistent permission from a prior launch, and do not infer valid camera geometry from sensor permission.
- Retain the physical-device relaunch test as an informational platform check, not as a CI-only pass criterion.

### Validation boundary

This update records the public issue details as visible on 2026-12-30. No TruckVision runtime code changed, no iPhone reproduction was performed, and no camera accuracy or manoeuvre-safety claim is made.
