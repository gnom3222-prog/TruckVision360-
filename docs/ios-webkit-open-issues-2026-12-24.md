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

## Additional camera-permission persistence report (checked 2027-01-01)

- [WebKit 280394](https://bugs.webkit.org/show_bug.cgi?id=280394) — reported 2024-09-25; still NEW when checked 2027-01-01; Bugzilla reports last modified 2026-07-08. The report describes camera permission being requested again after reload and notes that iPhone Home Screen web apps do not expose the same persistent per-site "Always Allow" choice described for Safari on macOS. A comment dated 2026-03-24 reports renewed permission prompts in a standalone PWA; a comment dated 2026-05-22 reports that suspending a device while a camera stream is still open can cause another prompt on resume, while stopping the stream before suspension avoided that prompt in the reporter's test.
- Treat this as a separate, broader persistence/lifecycle report from [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237), which specifically documents repeated prompts on Home Screen web-app cold launches, and [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895), which documents a no-prompt NotAllowedError after dismissing an in-app link sheet.
- Current TruckVision code already stops camera tracks on document-hidden and pagehide events and invalidates calibration. This is a best-effort lifecycle safeguard only: web-page lifecycle events may not arrive early enough before every OS suspension, and app code cannot persist or override the Home Screen web-app permission decision.
- Add a physical-device case: with the camera active in a Home Screen PWA, lock the iPhone, unlock/resume, then explicitly start the camera again; repeat after manually stopping the camera before locking. Record the exact iPhone model, iOS build, whether a permission prompt appears, track state, and whether fresh frames resume. Run the same case in a normal Safari tab as a separate control.
- Do not claim the app has fixed permission persistence based on this lifecycle handler or automated tests. Keep the existing no-auto-retry behavior and user-visible recovery guidance for NotAllowedError.

Reference: [WebKit Bugzilla #280394](https://bugs.webkit.org/show_bug.cgi?id=280394), checked 2027-01-01.

## Reproduction detail refresh — checked 2027-01-01

The live Bugzilla pages still show **NEW** for reports #332895, #327237, and #280394.

- **#332895**: the reporter's test device is an iPhone 15 Pro Max running iOS 27.2.1 (build 24B156). The reported sequence is: launch the installed Home Screen web app; grant a microphone request; open and dismiss a `target="_blank"` in-app link sheet; then explicitly request the camera. The next `getUserMedia({video:true})` reportedly rejects with `NotAllowedError` in 5–19 ms without presenting a prompt. The reporter recorded the lock in 3/3 test runs and a normal prompt in the 1/1 control run. Force-quitting and relaunching cleared the observed condition. These are the reporter's results, not TruckVision test results. The report's internal SafariServices explanation is explicitly static analysis, not a confirmed device diagnosis.
- **#327237**: comments dated 2026-12-25 and 2026-12-28 report repeated cold-launch prompts on iOS 26 and iOS 27.0.1 respectively; the 2026-12-30 comment links a separate Motion/Orientation permission report (#337957). The report remains NEW on the page checked 2027-01-01.
- **#280394**: comments dated 2026-03-24 and 2026-05-22 describe recurring prompts in standalone PWA use and a lock/resume case where stopping the stream before suspension avoided a prompt in that reporter's test. The report remains NEW; the page's last-modified date is 2026-07-08.

### Additional device QA case for #332895

On a physical iPhone, compare a normal Safari tab and an installed Home Screen PWA using the same HTTPS origin:

1. In the PWA, start camera only from the visible user button and grant the prompt.
2. Open and dismiss a harmless external `target="_blank"` link sheet, without leaving the app running.
3. Tap the camera button again. Record elapsed time to rejection, exact error name, whether a permission prompt appeared, and whether a fresh video frame arrived.
4. Repeat in a normal Safari tab as a control.
5. If the PWA reports `NotAllowedError` without a prompt, show the existing recovery guidance and do not automatically retry. Record force-quit/relaunch only as a user recovery observation, not as an app-controlled reset.

Do not infer the underlying Safari shell cause from the Bugzilla reporter's static analysis. Do not claim a runtime fix without repeatable physical-device results.

References: [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895), [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237), [WebKit #280394](https://bugs.webkit.org/show_bug.cgi?id=280394), checked 2027-01-01.


## Related motion/orientation permission report — checked 2027-01-01

- [WebKit 337957](https://bugs.webkit.org/show_bug.cgi?id=337957) — reported 2026-12-30; status NEW when checked 2027-01-01; latest visible comment 2026-12-31 23:53 PST. The report describes Home Screen web apps losing the DeviceMotionEvent / DeviceOrientationEvent permission decision across cold launches and prompting again after relaunch. Its reporter lists an iPhone 14 running iOS 27.2 and states that there is no persistent user setting for this permission in the Home Screen web app.
- This is a related platform permission-persistence issue, not evidence of a current TruckVision defect: a repository code search for `DeviceOrientationEvent`, `deviceorientation`, and `requestPermission` found no current use of those APIs. The camera measurement path uses `getUserMedia`; do not add motion-sensor dependence merely to work around camera behavior.
- If motion/orientation sensing is introduced later, require an explicit user gesture, handle missing APIs and `NotAllowedError`, and add Safari-tab versus Home Screen PWA cold-launch tests on physical devices. Do not promise persistent permission or infer permission state from an unsupported Permissions API query.

Reference: [WebKit Bugzilla #337957](https://bugs.webkit.org/show_bug.cgi?id=337957), checked 2027-01-01.
