# iOS Safari / Home Screen PWA: known WebKit risks

Audit date: 2027-01-02

This note records externally reported WebKit issues relevant to TruckVision 360. It is a test-planning aid, not a claim that every issue reproduces on every iPhone or iOS build.

## Open reports checked on 2027-01-02

- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895) — reported 2026-11-23; status NEW, last modified 2026-11-30. A Home Screen web app may reject a later `getUserMedia({video:true})` request with `NotAllowedError` and no permission prompt after an in-app `target=_blank` link sheet is opened and dismissed. The report describes force-quitting the web app as a way to clear that observed locked state. Treat this as a browser defect/workaround, not as an app-level permission reset API.
- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237) — reported 2026-10-12; status NEW, latest visible report update 2026-12-30. Home Screen web apps may ask for camera/microphone permission again after each cold launch. Do not promise persistent per-site camera permission in standalone mode.
- [WebKit 337957](https://bugs.webkit.org/show_bug.cgi?id=337957) — reported 2026-12-30; status NEW, latest visible comment 2026-12-31. Home Screen web apps may ask for Device Motion / Device Orientation permission again after each launch. A default-branch code search on 2027-01-02 found no `DeviceMotionEvent`, `deviceorientation`, or `requestPermission` usage in TruckVision 360. This report is therefore a future compatibility watch item, not a current camera defect; do not add motion sensors as a workaround for camera permission issues.

- [WebKit 336511](https://bugs.webkit.org/show_bug.cgi?id=336511) — reported 2026-12-16; status NEW, modified 2026-12-18. A Home Screen web app installed without the install-time `apple-mobile-web-app-status-bar-style=black-translucent` setting may launch in landscape with the software keyboard covering a focused field while `visualViewport` emits no resize/scroll signal. The report is device/configuration-specific; do not treat viewport events as a reliable keyboard-presence detector.
- [WebKit 336512](https://bugs.webkit.org/show_bug.cgi?id=336512) — reported 2026-12-16; status NEW, modified 2026-12-18. A standalone web app may launch or resume in landscape with a layout viewport shorter than the physical screen and a blank band at one edge. The report describes install-time status-bar metadata affecting which edge is affected. Do not infer usable physical clearance from CSS viewport height alone.
- [WebKit 336381](https://bugs.webkit.org/show_bug.cgi?id=336381) — reported 2026-12-16; status NEW, modified 2026-12-23. In iOS 27.3, Home Screen web apps may report incorrect or transient `visualViewport` values after orientation changes, including while the software keyboard is shown.

## TruckVision test requirements

1. Test camera permission in a normal Safari tab and in an installed Home Screen web app as separate environments.
2. In standalone mode, test cold launch, explicit user-gesture camera start, stop tracks, background/foreground, and cold relaunch. Record whether a permission prompt appears; do not infer persistent permission from the Permissions API alone.
3. Test an external `target=_blank` link while the app is installed, dismiss the in-app sheet, then explicitly tap the camera control. If `getUserMedia` rejects immediately with `NotAllowedError` and no prompt, show recovery guidance; do not loop automatic permission requests.
4. Keep camera use on an explicit user action. Stop all tracks when the user ends measurement or leaves the camera workflow.
5. After portrait/landscape changes and keyboard appearance, do not use a single `visualViewport` reading as a physical measurement. Wait for stable viewport dimensions and require fresh camera frames before enabling measurement.
6. On Home Screen PWA cold launch in landscape, test keyboard focus and the full-screen layout independently of orientation-change events; record `screen`, `innerHeight`, `visualViewport`, and safe-area values, but do not assume any one API describes the physical display bounds.
7. If viewport dimensions, video dimensions, calibration state, or frame freshness become invalid, invalidate the measurement session and require recalibration.
8. Verify the camera stream continues to deliver fresh frames during voice guidance. A fresh-frame callback alone does not prove that the image contains valid scene data.
9. Do not add Device Motion / Orientation permission requests unless a separately justified feature needs them. They are not a camera-permission fallback and introduce a distinct Home Screen permission lifecycle.

## Safety boundary

These browser reports do not establish that TruckVision's camera code is defective, nor do passing automated tests establish iPhone hardware compatibility. Physical-device testing on the supported iPhone/iOS combinations remains required.

No camera permission can be bypassed by application code. The app must respect browser prompts and provide a clear fallback when the browser refuses access.

This documentation-only change does not modify `voice.js`, camera runtime code, vehicle physics, or planner eligibility.

## Safari 27.3 keyboard viewport capability (checked 2026-12-24)

WebKit's Safari 27.3 release notes (2026-12-14) document support for the viewport meta key `interactive-widget` with `resizes-visual`, `resizes-content`, and `overlays-content`. This is a platform capability, not proof that every layout behaves correctly in Safari tabs and Home Screen web apps.

TruckVision deliberately does not switch the global viewport to `interactive-widget=resizes-content` in this change. The camera workflow depends on stable correspondence between the displayed video frame, viewport, and calibration. Keep the existing viewport-change invalidation and require a fresh calibration after relevant viewport/video geometry changes. Test any future viewport policy in both Safari-tab and standalone modes before adopting it.

Reference: [WebKit Features for Safari 27.3](https://webkit.org/blog/18661/webkit-features-for-safari-27-3/) and [Safari 27.3 release notes](https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes).
