# iOS Safari / Home Screen PWA: known WebKit risks

Audit date: 2026-12-24

This note records externally reported WebKit issues relevant to TruckVision 360. It is a test-planning aid, not a claim that every issue reproduces on every iPhone or iOS build.

## Open reports checked on 2026-12-24

- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895) — reported 2026-11-23; status NEW, last modified 2026-11-30. A Home Screen web app may reject a later `getUserMedia({video:true})` request with `NotAllowedError` and no permission prompt after an in-app `target=_blank` link sheet is opened and dismissed. The report describes force-quitting the web app as a way to clear that observed locked state. Treat this as a browser defect/workaround, not as an app-level permission reset API.
- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237) — reported 2026-10-12; status NEW, modified 2026-12-20. Home Screen web apps may ask for camera/microphone permission again after each cold launch. Do not promise persistent per-site camera permission in standalone mode.

- [WebKit 336511](https://bugs.webkit.org/show_bug.cgi?id=336511) — reported 2026-12-16; status NEW, modified 2026-12-18. A Home Screen web app installed without the install-time `apple-mobile-web-app-status-bar-style=black-translucent` setting may launch in landscape with the software keyboard covering a focused field while `visualViewport` emits no resize/scroll signal. The report is device/configuration-specific; do not treat viewport events as a reliable keyboard-presence detector.
- [WebKit 336512](https://bugs.webkit.org/show_bug.cgi?id=336512) — reported 2026-12-16; status NEW, modified 2026-12-18. A standalone web app may launch or resume in landscape with a layout viewport shorter than the physical screen and a blank strip at one edge. The report describes install-time status-bar metadata affecting which edge is affected. Do not infer usable physical clearance from CSS viewport height alone.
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

## Safety boundary

These browser reports do not establish that TruckVision's camera code is defective, nor do passing automated tests establish iPhone hardware compatibility. Physical-device testing on the supported iPhone/iOS combinations remains required.

No camera permission can be bypassed by application code. The app must respect browser prompts and provide a clear fallback when the browser refuses access.

This documentation-only change does not modify `voice.js`, camera runtime code, vehicle physics, or planner eligibility.

## Safari 27.3 keyboard viewport capability (checked 2026-12-24)

WebKit's Safari 27.3 release notes (2026-12-14) document support for the viewport meta key `interactive-widget` with `resizes-visual`, `resizes-content`, and `overlays-content`. This is a platform capability, not proof that every layout behaves correctly in Safari tabs and Home Screen web apps.

TruckVision deliberately does not switch the global viewport to `interactive-widget=resizes-content` in this change. The camera workflow depends on stable correspondence between the displayed video frame, viewport, and calibration. Keep the existing viewport-change invalidation and require a fresh calibration after relevant viewport/video geometry changes. Test any future viewport policy in both Safari-tab and standalone modes before adopting it.

Reference: [WebKit Features for Safari 27.3](https://webkit.org/blog/18661/webkit-features-for-safari-27-3/) and [Safari 27.3 release notes](https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes).


## Follow-up audit (checked 2026-12-26)

The following Home Screen web app reports remain relevant to the landscape camera/measurement workflow. They are browser reports, not proof that every device reproduces the issue:

- [WebKit 336381](https://bugs.webkit.org/show_bug.cgi?id=336381) — status NEW, last modified 2026-12-23. After a foreground landscape-to-portrait rotation, focusing an input may no longer shrink `visualViewport` or `innerHeight`; the keyboard can cover the field without a useful viewport event. The report includes repeated observations on iPhone 15 Pro Max / iOS 27.3.
- [WebKit 336511](https://bugs.webkit.org/show_bug.cgi?id=336511) — status NEW, last modified 2026-12-18. A Home Screen app installed without the install-time `black-translucent` status-bar metadata may launch in landscape with the keyboard covering a focused field while `visualViewport` emits no resize/scroll event.
- [WebKit 336512](https://bugs.webkit.org/show_bug.cgi?id=336512) — status NEW. A standalone app launched or resumed in landscape may expose a layout viewport about 59 CSS points shorter than the physical screen, leaving a blank strip. The affected edge depends on install-time status-bar metadata.
- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237) — status NEW; a comment dated 2026-12-25 reports camera/microphone permission prompts recurring on each Home Screen app cold launch.
- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895) — status NEW; the report describes an immediate `NotAllowedError` without a prompt after dismissing an in-app external-link sheet, until the Home Screen app is force-quit.

### Additional regression requirements

9. Test fresh Home Screen installs separately from existing installs; install-time metadata can affect standalone viewport geometry.
10. Launch and resume directly in landscape, then rotate landscape → portrait → landscape while the app remains foregrounded. Repeat after background/foreground and cold launch.
11. Focus and blur every measurement input with the software keyboard visible. Do not rely on `visualViewport.resize`, `visualViewport.scroll`, `innerHeight`, or a single CSS viewport value as proof that the keyboard is absent or that physical clearance is available.
12. If viewport dimensions disagree with screen/orientation history, become implausible, or fail to stabilize, disable measurement and require a fresh camera/calibration session. Never derive a safety clearance from the missing viewport area.
13. Re-run the camera-permission flow after opening and dismissing an external link sheet. On immediate `NotAllowedError` with no prompt, stop retrying and show the documented force-quit/reopen recovery guidance; do not loop permission requests.

These additions are test-planning documentation only. They do not change camera permissions, camera runtime, physics, planner decisions, or voice behavior. Physical-device validation remains required.


## Permission-report detail refresh (checked 2026-12-26)

- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237) remains NEW. Its 2026-12-25 comment reports repeated camera/microphone prompts after each Home Screen web-app cold launch; the reporter's test device was iPhone 14 on iOS 26.6.2. Treat this as a reported configuration, not a universal result or a confirmed result on TruckVision's target iPhone.
- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895) remains NEW. The report describes a Home Screen web app on iPhone 15 Pro Max / iOS 27.2.1 where, after an in-app external-link sheet is dismissed, a later camera request can reject with `NotAllowedError` within milliseconds and show no permission prompt; force-quitting the web app cleared the observed lock in the reporter's reproduction. The behavior is browser-owned and cannot be reset by TruckVision code.

For both reports, keep the current fail-closed behavior: one explicit user action per request, no automatic retry loop, stop any acquired tracks on cancellation, and show recovery instructions on a silent denial. Validate Safari-tab and installed-PWA behavior separately on the actual supported iPhone/iOS build before making compatibility claims.


## Camera permission state versus usable video (checked 2026-12-26)

The 2026-12-10 W3C Media Capture and Streams Candidate Recommendation Draft explicitly notes that a Permissions API result of `granted` is not a guarantee that `getUserMedia()` will succeed. Device availability, constraints, capture state, and other user-agent conditions can still prevent capture.

TruckVision must therefore treat permission state as diagnostic information only. A measurement session may become active only after all of the following are true:

- `getUserMedia()` resolves from the explicit camera-button action;
- the selected video track exists and reports `readyState === "live"`;
- the video element has non-zero intrinsic `videoWidth` and `videoHeight`;
- a fresh frame has actually been presented after the current calibration/session start;
- the stream remains live and frame freshness remains within the camera module's configured limit.

If any condition fails, stop or invalidate the measurement session, preserve the permission error for diagnosis, and do not infer that a granted permission means a usable camera image. Do not retry automatically after denial or a silent `NotAllowedError`.

Reference: [W3C Media Capture and Streams, 2026-12-10 CRD](https://www.w3.org/TR/2026/CRD-mediacapture-streams-20261210/).

This is a documentation/test-contract clarification only. It does not change camera runtime code or claim physical-device validation.
