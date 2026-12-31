# iOS 27 Home Screen PWA landscape regression test plan

Date: 2026-12-26

## Why this test plan exists

WebKit bug [336512](https://bugs.webkit.org/show_bug.cgi?id=336512), reported 2026-12-16 and still NEW when checked on 2026-12-26, documents a Home Screen web app launched directly in landscape on iOS 27.3 with a shortened layout viewport. On the reported iPhone 15 Pro Max, the screen height was 430 pt while `innerHeight` and `visualViewport.height` were 371 pt, leaving a 59 pt unpainted band. Rotating to portrait and back temporarily restored the expected height until the next landscape launch/background transition.

Related WebKit reports:
- [336511](https://bugs.webkit.org/show_bug.cgi?id=336511): landscape software keyboard does not change `visualViewport` for the affected install.
- [336381](https://bugs.webkit.org/show_bug.cgi?id=336381): keyboard/visual viewport state can remain broken after landscape-to-portrait rotation.
- [332895](https://bugs.webkit.org/show_bug.cgi?id=332895): a Home Screen web app can silently receive `NotAllowedError` for camera access after an in-app external-link sheet is dismissed.
- [327237](https://bugs.webkit.org/show_bug.cgi?id=327237): camera/microphone permission may be requested again on each cold launch.

These are WebKit/iOS platform reports, not proof that TruckVision has reproduced each failure.

## Important implementation boundary

Do not add `apple-mobile-web-app-status-bar-style=black-translucent` as a presumed fix. Bug 336512 reports that the install-time value can change which edge contains the missing band, but does not remove the viewport shortfall. The status-bar mode is captured when the Home Screen icon is added, so changing the meta tag also requires a remove/re-add install test. No CSS-only workaround is claimed here.

Do not infer available screen height from `screen.height` alone. Treat `innerHeight`, `document.documentElement.clientHeight`, `visualViewport.height`, `visualViewport.offsetTop`, orientation angle, and safe-area insets as separate observations. A disagreement is a layout diagnostic, not a basis for camera geometry or vehicle clearance.

## Manual iPhone test matrix

Run on a physical iPhone with the production HTTPS deployment. Record device model, exact iOS/Safari build, install date, whether the icon was freshly added, and whether the app was launched directly in portrait or landscape.

| Case | Procedure | Record / expected application behavior |
|---|---|---|
| L1 | Freshly add TruckVision to Home Screen; force-quit; hold landscape; launch from icon | Record screen, layout, and visual viewport dimensions on load. Flag any unexplained viewport shortfall; do not silently scale vehicle geometry. |
| L2 | While in landscape, rotate portrait then landscape | Record every resize/orientation event and compare dimensions before/after. Do not treat temporary recovery as a permanent fix. |
| L3 | Force-quit while landscape; relaunch landscape | Repeat L1 and check whether the original shortfall returns. |
| L4 | Focus each measurement input in landscape | Record keyboard visibility and visual viewport changes. If the keyboard covers an input without a viewport signal, block that measurement action and provide a manual dismissal/recovery instruction. |
| L5 | Start camera from an explicit user tap in Safari tab | Confirm permission prompt, rear-camera selection, live track, and fresh-frame gate. |
| L6 | Start camera from an explicit user tap in Home Screen PWA | Record permission prompt behavior separately from Safari tab behavior. No automatic retry is allowed. |
| L7 | Grant camera, open and dismiss an external `target=_blank` link sheet, tap camera again | If `NotAllowedError` occurs without a prompt, keep measurements blocked; explain that the user may need to force-quit/reopen the PWA or use Safari. Never loop permission requests. |
| L8 | Stop camera, force-quit, relaunch PWA, explicitly tap camera | Record whether iOS asks again. A repeated prompt is not a code-level failure if the platform does not persist Home Screen PWA grants; never claim persistent permission. |
| L9 | Repeat L1-L8 with both landscape directions | Record orientation angle and safe-area readings; do not assume left/right landscape behave identically. |

## Acceptance criteria

- Camera acquisition occurs only after an explicit user action.
- A denied or silently rejected camera request leaves no active stream and no measurement-ready state.
- A fresh-frame requirement remains in force after camera start, resume, rotation, or viewport invalidation.
- Any viewport inconsistency invalidates the current screen-space calibration; it must not be converted into physical gate dimensions.
- Measurement controls remain reachable and unobscured by the software keyboard; otherwise the relevant measurement step is blocked with an explanation.
- No recommendation or clearance claim is upgraded because a PWA layout test passes.
- `voice.js` and the voice assistant remain untouched.

## What automated tests can and cannot prove

Node/unit tests can verify our own state transitions, explicit user-action gating, frame freshness, and calibration invalidation. They cannot reproduce iOS Home Screen permission UI, install-time chrome behavior, native keyboard occlusion, or the physical viewport compositor. The matrix above requires a real device and recorded observations.

## Status

This is a test-plan/documentation change only. It does not fix WebKit, certify iPhone compatibility, calibrate a Volvo FH, or validate an articulated vehicle's collision envelope.
