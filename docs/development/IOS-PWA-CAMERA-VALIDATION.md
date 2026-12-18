# iPhone Safari / Home Screen PWA camera validation

Status: manual device-test protocol; not a claim that physical-device testing has passed.

## Safety and privacy

- Use HTTPS and a real iPhone. Browser automation and desktop emulation do not validate iOS permission UI, camera hardware, thermal behavior, or Home Screen web-app lifecycle.
- Start capture only after an explicit user tap on the camera-start control. Explain why camera access is needed before the browser prompt.
- Do not retry `getUserMedia()` automatically after `NotAllowedError`, `SecurityError`, or a missing permission prompt.
- Never treat an active MediaStreamTrack or advancing video timestamps as proof that the displayed image is optically correct, calibrated, or non-black.
- Keep measurement locked until fresh frames are observed and a new calibration is completed after stream/video-layer recovery.

## Test matrix

Record iPhone model, exact iOS build, Safari version, installed-PWA status, origin, test date, and result for every row.

| ID | Context / action | Expected behavior | Evidence to record |
|---|---|---|---|
| S1 | Open HTTPS site in Safari; tap Start camera | A browser permission request is initiated only from the tap; rear camera is requested | Screen recording; permission result; track settings |
| S2 | Deny permission, then tap Start again | No hidden retry loop; clear explanation and user-controlled recovery | Error name/message; whether prompt appears |
| S3 | Grant permission; stop camera; tap Start again | New capture is user initiated; no stale track is reused | Track IDs and readyState before/after |
| S4 | Background Safari, lock/unlock, return | Stale frames block measurement; recovery is explicit; calibration is invalidated when required | Frame IDs/timestamps; measurement-lock state |
| S5 | Simulate/observe ended track | Capture is marked unavailable; no attempt to revive an ended track | ended event and UI state |
| P1 | Add HTTPS site to Home Screen; launch installed web app; tap Start | Permission behavior is recorded separately from Safari; no assumption that Safari site settings carry over | Prompt/no prompt and OS build |
| P2 | Grant camera; open and dismiss an external `target=_blank` link; tap Start again | If `NotAllowedError` occurs without prompt, show recovery guidance; do not loop/retry | Error name and elapsed time; app restart result |
| P3 | Force-quit PWA and relaunch; tap Start | A new user gesture initiates a fresh request; record whether iOS prompts again | Prompt/no prompt and track state |
| P4 | Return from background with video layer frozen but track live | Manual video-layer recovery may be offered; measurements remain locked until fresh frames and recalibration | Track readyState, frame callback sequence, calibration state |
| P5 | Open the same origin in Safari after PWA failure | Safari is a documented fallback, not an automatic redirect or permission bypass | Result in Safari and PWA |

## Known platform reports to include in test notes

- WebKit bug 332895 (reported 2026-11-23) describes a Home Screen web-app permission-dialog lock after opening and dismissing an in-app external-link sheet. The report's author observed `NotAllowedError` without a prompt until force-quitting the web app. This is a reported reproduction, not a guarantee for every device or release: https://bugs.webkit.org/show_bug.cgi?id=332895
- WebKit bug 327237 (reported 2026-10-12) reports camera/microphone permission prompts on each cold launch of Home Screen web apps: https://bugs.webkit.org/show_bug.cgi?id=327237
- MDN documents that `getUserMedia()` requires a secure context and can reject with `NotAllowedError` when permission or policy denies access: https://developer.mozilla.org/en-US/docs/Web/API/MediaDevices/getUserMedia

## Release gate

Do not mark iPhone/PWA camera validation complete until all applicable rows have dated device evidence on the target iPhone and supported iOS build. A green CI run validates automated code tests only; it cannot substitute for these manual tests. Any missing prompt, stale/black image, ended track, or unrepeatable calibration keeps camera measurement unavailable.

This protocol does not certify measurement accuracy, gate clearance, obstacle detection, vehicle geometry, or manoeuvre safety.
