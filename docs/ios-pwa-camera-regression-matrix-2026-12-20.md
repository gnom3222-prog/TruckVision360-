# iPhone Safari / Home Screen PWA camera regression matrix

Updated: 2026-12-20

## Scope

This checklist covers camera permission and stream lifecycle behavior for the browser-based gate/space measurement flow. It does not certify camera measurement accuracy, vehicle clearance, or manoeuvre safety.

## Current WebKit reports to track

- WebKit [#332895](https://bugs.webkit.org/show_bug.cgi?id=332895), reported 2026-11-23: a Home Screen web app can start rejecting a later `getUserMedia({ video: true })` request with `NotAllowedError` and no prompt after an in-app `target="_blank"` link sheet is opened and dismissed. The report describes reproduction on iPhone 15 Pro Max / iOS 27.2.1.
- WebKit [#327237](https://bugs.webkit.org/show_bug.cgi?id=327237), reported 2026-10-12: Home Screen web apps may ask for camera/microphone permission again after every cold launch. The report describes iOS 26.6.2 on iPhone 14.

These are WebKit bug reports, not proof that every iPhone/iOS build is affected. Recheck status and reproduce on the target device before attributing a field failure to either report.

## Required application behavior

1. Request video only after an explicit user action. Do not request audio for gate measurement.
2. Use a secure context and request the rear-facing camera with `facingMode: "environment"`; verify returned track settings when available, but do not claim that Safari has identified the physical 1× lens.
3. Treat `getUserMedia()` rejection as a failed camera start. Do not silently retry in a loop or infer that a prior permission grant guarantees a working stream.
4. On explicit stop, page teardown, or transition to a state where capture must stop, stop every media track and clear the video element's `srcObject`.
5. If the Home Screen PWA returns `NotAllowedError` without showing a prompt, explain that the current launch may be stuck in a WebKit permission state. Offer a deliberate user-driven recovery path: close the standalone app fully and retry; if it still fails, open the same HTTPS origin in a normal Safari tab and use its site camera setting. Never describe this as a guaranteed fix.
6. Invalidate calibration and any pending measurement when the stream stops, frame freshness fails, video dimensions change, or the document resumes with an untrusted camera state.
7. Keep measurement unavailable until a fresh frame is confirmed and the operator's independent reference/plane checks are complete.

The W3C Media Capture and Streams specification explicitly notes that a `granted` permission state does not guarantee `getUserMedia()` will succeed. See https://www.w3.org/TR/mediacapture-streams/.

## Manual acceptance matrix

Record device model, exact iOS build, browser mode, date, and outcome for every run.

| Scenario | Expected application result | Evidence to record |
|---|---|---|
| First camera start in Safari tab | User gesture triggers one permission request; rear video starts only after success | Prompt behavior, error name, track settings, video dimensions |
| First camera start in Home Screen PWA | User gesture triggers one permission request; no audio requested | Prompt behavior, error name, track settings |
| Stop and start again in same launch | Tracks are stopped; next explicit start is handled without stale stream/calibration reuse | Track readyState, frame timestamp, calibration reset |
| Cold relaunch of Home Screen PWA | A new explicit start is offered; repeated prompt behavior is documented, not hidden | Whether prompt repeats, exact iOS build |
| Open and dismiss an external in-app link sheet, then start camera | Failure is surfaced clearly; no automatic retry loop | Whether `NotAllowedError` occurs and recovery behavior |
| Resume after background/screen lock | Old calibration is invalidated until a fresh stream/frame is confirmed | Visibility transitions, stream state, fresh-frame evidence |
| Deny permission | Measurement remains blocked and instructions are shown | Error name and visible recovery text |
| Camera already in use / unavailable | Measurement remains blocked with a distinct error message | Error name and browser behavior |

## Measurement and safety boundary

A live video stream is not a calibrated measuring instrument. Perspective, lens distortion, rolling shutter, camera pose, reference-plane mismatch, operator point selection, and reference-object uncertainty can all affect dimensions. The camera workflow must retain its uncertainty and independent-reference checks. A successful camera permission request or a repeatable image measurement does not establish a safe vehicle clearance.

## Release gate

Do not mark iPhone/PWA camera acceptance complete until the matrix has been run on the target iPhone in both Safari tab and installed Home Screen PWA modes, with exact OS build and repeatable results recorded. Automated JavaScript tests cannot replace this device test.


## Safari 27.3 release-note check (2026-12-20)

Apple lists Safari 27.3 as released on 2026-12-14 for iOS 27.3 and other platforms: https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes.

The published Safari 27.3 release notes were reviewed on 2026-12-20. They do not mention WebKit Bugzilla #332895 or #327237, nor a fix for the specific Home Screen PWA camera-permission behaviors described in those reports. This is only a release-note check; it is not evidence that the bugs affect every iOS 27.3 device, nor proof that no related implementation change exists outside the published notes.

Keep both scenarios in the physical-device acceptance matrix. Record the exact iOS build and test Safari tab and installed Home Screen PWA separately. Do not mark the permission regression closed based on the Safari version alone.


## Safari 27.4 beta release-note check (2026-12-20)

Apple's Safari release-notes index lists Safari 27.4 Beta as released on 2026-12-15 (build 20626.2.3). This is a beta release, not evidence that the production iOS 27.3 behavior has changed. The published 27.4 beta notes were checked on 2026-12-20; they do not identify WebKit Bugzilla #332895 or #327237 as fixed. Keep both permission scenarios open and repeat them on the exact target iOS build. Do not treat beta release notes as device validation or as a workaround.

Source: https://developer.apple.com/documentation/safari-release-notes/ (Safari 27.4 Beta Release Notes, released 2026-12-15).
