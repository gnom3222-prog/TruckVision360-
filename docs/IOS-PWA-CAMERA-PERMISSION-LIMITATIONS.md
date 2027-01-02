# iPhone Safari / Home Screen PWA: camera permission limitations

Status: operational test guidance; not a workaround for WebKit defects.

## Why this matters

The camera uses `navigator.mediaDevices.getUserMedia()`. It requires a secure context (HTTPS), browser support, and an explicit user permission. A page cannot grant or persist permission on the user's behalf.

Two current WebKit reports are relevant:

- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237), reported 2026-10-12 and updated in comments through 2026-12-30: Home Screen web apps may ask for camera/microphone permission again after every cold launch. Safari's per-site persistent permission is not available in the same way to a Home Screen web app.
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895), reported 2026-11-23 and reproduced 2026-11-24 on iPhone 15 Pro Max / iOS 27.2.1: after opening and dismissing an in-app external-link sheet (`target="_blank"`), a later `getUserMedia()` call in the Home Screen web app may reject with `NotAllowedError` without showing a permission prompt. The report says force-quitting and relaunching clears that particular state.

These are platform reports, not proof that every iPhone or iOS build is affected. Re-test on the actual device and OS version.

## Application behaviour

1. Request camera access only from a clear, direct user action (for example, tapping **Включить камеру**). Do not request it automatically on page load, service-worker activation, or timer callbacks.
2. Keep the camera workflow in the same app context. Avoid opening external `target="_blank"` links while a camera session is active.
3. Before an intentional navigation away from the camera workflow, stop every active `MediaStreamTrack` and mark the camera session as stopped.
4. When returning, require a fresh user tap before calling `getUserMedia()`. Do not retry in a loop and do not claim that permission was granted.
5. If the call rejects with `NotAllowedError`, show a plain-language message: camera access was not granted or the browser blocked the request. Offer a user-initiated retry and, for the affected Home Screen PWA state, explain that force-quitting and reopening the PWA may be necessary. Never try to bypass the OS permission.
6. Treat a successful stream as camera availability only. It does not validate lens identity, optical zoom, camera intrinsics, distortion, rolling shutter, measurement accuracy, or gate geometry.

## Device test matrix

Run each case separately on the same iPhone and record exact iOS version, Safari version, launch mode, and outcome.

| Case | Procedure | Record |
|---|---|---|
| Safari tab, first use | Open the HTTPS app and tap the camera button | Prompt, selected camera, stream start |
| Safari tab, repeat | Stop tracks, tap camera button again | Whether a new prompt appears |
| Home Screen PWA, cold launch | Force-quit, relaunch, tap camera button | Whether permission is requested again |
| PWA, background/foreground | Start camera, background app, return | Track state and recovery |
| PWA, external link | Stop camera, open and dismiss external link, tap camera button | Whether `NotAllowedError` occurs |
| PWA, denied permission | Deny access, then use the app's explicit retry | No automatic retry; clear guidance |
| Orientation change | Rotate device during calibration | Calibration invalidated and reacquired |

Do not deliberately keep a camera stream running during navigation tests. Do not treat a successful test on one iOS build as proof for all iPhones.

## Measurement safety boundary

A live preview and permission success do not establish measurement accuracy. Gate dimensions must still pass the application's repeated-frame, calibration, uncertainty, and independent-reference checks. Confirm critical dimensions with a tape/laser measure before using them in a route calculation. If calibration or uncertainty is missing, stale, or outside limits, withhold route-safety claims and recommendations.

## References

- [MDN: MediaDevices.getUserMedia()](https://developer.mozilla.org/en-US/docs/Web/API/MediaDevices/getUserMedia)
- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237)
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895)
- [Apple: Requesting authorization to capture and save media](https://developer.apple.com/documentation/avfoundation/requesting-authorization-to-capture-and-save-media)
