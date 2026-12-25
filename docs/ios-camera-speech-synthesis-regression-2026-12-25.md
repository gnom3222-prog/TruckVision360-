# iPhone camera + Russian speech synthesis regression matrix (2026-12-25)

## Why this test exists

TruckVision's `voice.js` uses `speechSynthesis.speak()` while the camera may be active. WebKit bug 218815 was marked RESOLVED FIXED after a WebKit change landed on 2026-11-07 (commit `561aa7408385`). However, reports in the same bug described a recurrence on iOS 27.0/27.2: on iOS 27.0.1, a test setup observed both audio and video capture tracks muting during speech synthesis, with video remaining at 0 fps and no `unmute` event. The report noted a control on iOS 26.7 without the failure. The bug page does not establish which shipping iOS/Safari releases contain the fix.

Source: https://bugs.webkit.org/show_bug.cgi?id=218815
Related camera/PWA permission reports:
- https://bugs.webkit.org/show_bug.cgi?id=327237
- https://bugs.webkit.org/show_bug.cgi?id=332895

## Required physical-device matrix

Run each case on the target iPhone in Safari and in the installed Home Screen PWA, recording the exact iOS build and Safari/WebKit version.

| Case | Action | Required observation |
|---|---|---|
| A | Start camera from the explicit camera button; wait for fresh frames | Camera track is live; distinct frame IDs advance; measurement remains unavailable until freshness is confirmed |
| B | Keep camera active; enable voice and trigger one short spoken instruction | Record `mute`, `unmute`, `ended`, `readyState`, `muted`, video `readyState`, `currentTime`, and frame ID progression |
| C | Repeat several voice instructions while camera is active | Fresh-frame monitor must stop on `mute`; no measurement may be locked while muted or stale |
| D | If the track unmutes, wait for a new sequence of distinct fresh frames | Measurement may resume only after the monitor independently confirms freshness again |
| E | If no `unmute` arrives, stop the camera and request it again only after a new explicit user tap | No automatic permission retry; report the platform failure and show user-directed recovery instructions |
| F | Repeat after background/foreground, screen lock/unlock, and a Home Screen cold launch | Record permission prompts, track lifecycle, and freshness recovery separately |

## Acceptance and safety boundary

- A `mute` event immediately invalidates the active measurement frame and stops freshness observation.
- A still-live `MediaStreamTrack` with `muted === true` is not usable measurement evidence.
- A missing `unmute` event must leave measurement blocked. Do not synthesize an unmute or treat `readyState === "live"` as proof of frames.
- Recovery must preserve the explicit user gesture requirement for `getUserMedia()`; never loop automatic permission requests.
- Do not modify `voice.js` as part of this test-only work. Do not disable speech guidance based only on an unverified platform report.
- Automated tests can verify state handling, but only physical iPhone tests can establish the shipping OS behaviour.
- Fresh frame callbacks do not prove optical validity, lens identity, calibration accuracy, or collision safety.

## Current implementation relationship

The camera freshness monitor is deliberately independent of speech synthesis. The camera module must stop freshness observation on track mute/stop and must require newly observed distinct frames after a successful restart/unmute. This matrix validates that contract with the existing voice assistant without changing its code.