# iPhone camera freshness: mainline integration audit

Audit date: 2026-12-25
Audited main HEAD: `5c4c752565792cc6b49c704fdb61cd10aed2d56b`
Audited camera file blob: `653bd543e6a764d484b77b97c419c36fe564afef`

## Finding

The current `main` version of `camera-measure.js` validates HTTPS availability, explicitly requests the rear-facing camera from the user-triggered start flow, checks the returned video track/settings, handles `mute`, `unmute`, `ended`, stops tracks on stop/background, and invalidates calibration when the stream is interrupted.

However, the audited mainline file does not contain a frame-freshness monitor: it has no `requestVideoFrameCallback` use and does not compare distinct presented-frame IDs or monotonic frame timestamps before accepting a measurement frame. A stream object and nonzero `videoWidth/videoHeight` are not proof that new frames are arriving.

## Existing candidate change

PR [#188 — detect stale video frame delivery](https://github.com/gnom3222-prog/TruckVision360-/pull/188) contains a deterministic freshness monitor and camera integration. Its current head is `1661f858d76f095fdb7f4d7b723bdd26c7bc81f8`; the PR reports successful `TruckVision 360 checks` and `Vehicle physics tests` for that exact head (workflow runs 51372375001 and 51372374853).

At this audit, PR #188 remains open and Draft, and GitHub reports `mergeable: false`. Its recorded base SHA is `3a48bcd39496fd0aa48b30fe949550199f742f0f`, while current main is `5c4c752565792cc6b49c704fdb61cd10aed2d56b`. Do not merge it blindly or replace the current main camera file with the older branch version. Rebase/cherry-pick the freshness logic onto current main while preserving current camera permission, measurement, and Service Worker cache behavior, then run both workflows on the exact new head.

## Required fail-closed behavior

1. A camera measurement must remain disabled until a fresh sequence of distinct frames is observed using a monotonic clock.
2. A stale frame, frozen `currentTime`, muted/ended track, hidden page, missing monitor module, or timestamp/frame-ID error must invalidate the current measurement session and calibration.
3. Restarting observation after a successful camera start/unmute must establish freshness again; do not assume an `unmute` event will always arrive.
4. Camera access must remain behind an explicit user gesture and the browser's permission prompt. Never loop permission requests or attempt to bypass browser permission policy.
5. A fresh callback sequence proves frame delivery only. It does not prove that the image is non-black, optically correct, undistorted, or geometrically calibrated.

## iOS / Home Screen PWA regression cases checked 2026-12-25

- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237) remains NEW; modified 2026-12-20. The report describes camera/microphone permission being requested again after each cold launch of a Home Screen web app. Do not promise persistent standalone permission.
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895) remains NEW; modified 2026-11-30. The report describes a Home Screen web app camera request failing with `NotAllowedError` and no prompt after an external `target=_blank` in-app sheet is dismissed; the reporter says force-quitting the web app clears the state.

Test Safari tab and installed Home Screen PWA separately. Include cold launch, explicit camera start, stop tracks, background/foreground, external-link sheet dismissal, subsequent camera start, and cold relaunch. Record the exact iOS build, launch mode, prompt appearance, error name, request duration, track state, and frame freshness.

## Scope and limitations

This is an audit note only. It does not claim that either WebKit issue reproduces on every iPhone, that the monitor has been tested on physical hardware, or that a fresh frame is a valid measurement. No vehicle physics, planner, safety approval, or `voice.js` behavior is changed by this note.
