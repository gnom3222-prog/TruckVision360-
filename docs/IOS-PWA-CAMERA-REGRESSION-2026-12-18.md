# iPhone Safari / Home Screen camera regression checklist — 2026-12-19

## Scope

This checklist supplements the PWA acceptance work with currently open WebKit reports. It is a test protocol, not a claim that TruckVision 360 has been tested on physical iPhone hardware.

## Public WebKit reports checked on 2026-12-19

- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895), reported 2026-11-23, status NEW, priority P2 / Major when checked. The reporter describes a Home Screen web app where granting microphone access, opening and dismissing an in-app `target="_blank"` link sheet, and then requesting camera access causes `getUserMedia({video:true})` to reject with `NotAllowedError` without a permission prompt. The reported recovery is force-quitting and relaunching the web app. This is a reporter's reproduction, not an independently verified TruckVision result.
- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237), reported 2026-10-12, status NEW when checked. The reporter describes camera/microphone permission prompts recurring after each cold launch of an iOS Home Screen web app.
- [WebKit Safari 26 release notes](https://webkit.org/blog/17333/), published for Safari 26.0. On iOS 26, adding a site to the Home Screen opens it as a web app by default; the user can turn off **Open as Web App** when adding it to keep a browser bookmark experience. Test both launch modes rather than treating every Home Screen icon as the same runtime.

## Required manual test matrix

Run on a physical supported iPhone, recording exact iPhone model, iOS build, Safari version, installation mode, and test date. Do not infer success from desktop browser tests or CI.

1. Open the HTTPS site in a normal Safari tab; tap the explicit **Start camera** control; verify that the browser permission prompt is user-initiated.
2. Deny permission; verify that no frame can be calibrated, captured, or used for a measurement.
3. Grant permission; verify the active video track, actual video dimensions, and fresh-frame monitor before enabling calibration.
4. Stop the camera; verify all tracks are stopped and measurement state is invalidated.
5. Background the page and return; verify that the previous calibration and frame lock cannot be reused until a fresh frame is observed.
6. Add the site to the Home Screen with **Open as Web App** enabled; repeat steps 1–5 after a cold launch. Record whether iOS asks again; repeated prompting is a platform observation, not a reason to weaken the explicit user-action gate.
7. Repeat the add-to-Home-Screen flow with **Open as Web App** disabled (browser bookmark mode). Confirm that it opens in Safari and compare permission behavior. Do not describe this as an installed standalone PWA.
8. In the installed web app, open and dismiss a `target="_blank"` link, then tap **Start camera**. Record prompt behavior and error name/timing. If the reported silent `NotAllowedError` occurs, stop testing that PWA session; do not loop automatic retries. Force-quit/relaunch only as a documented recovery experiment, then repeat from a fresh session.
9. Repeat in a normal Safari tab as a control using the same origin and permission settings.
10. Verify that every failed, denied, stale, muted, ended, or unavailable stream leaves measurement disabled and displays an actionable message.
11. Verify that camera success does not claim lens identity, optical calibration, distortion correction, correct scale outside the reference plane, or independent measurement verification.

## Acceptance criteria

- `getUserMedia` is invoked only from an explicit user action.
- No automatic retry loop and no permission bypass.
- No measurement is enabled until the video track is live and the freshness monitor confirms distinct recent frames.
- Stream stop, track mute/end, page hidden, orientation change, or camera failure invalidates frame locks and affected calibration/repeatability state.
- A failed PWA permission request gives a clear recovery instruction and does not silently fall back to another camera or accept stale imagery.
- Gate/obstacle measurements remain subject to independent tape/laser checks, coplanarity confirmation, repeatability screening, and stated uncertainty bounds.

## Evidence to attach to a device run

Record the device/OS/browser versions, launch mode (Safari tab, Home Screen web app, or Home Screen browser bookmark), permission state, action sequence, error name and elapsed time, frame dimensions, whether distinct frames advanced, and screenshots/logs with personal/device identifiers removed. Do not store camera images or device identifiers unless separately justified and explicitly consented.

## Safety boundary

Passing this checklist validates only the tested browser-camera workflow on the recorded device/software combination. It does not validate camera optics, 3D reconstruction, gate dimensions, vehicle calibration, obstacle detection, articulated swept-volume clearance, or real-world manoeuvre safety. No physical iPhone test is claimed by this document.

## Exact WebKit 332895 reproduction sequence

The reported trigger is more specific than a generic external-link round trip. On a physical iPhone Home Screen web app, the reporter's sequence is:

1. Force-quit and relaunch the installed web app.
2. Request microphone access from a separate minimal test control and grant it.
3. Open and dismiss an ordinary `target="_blank" rel="noopener"` link using the in-app sheet.
4. From an explicit user tap, request camera access with `getUserMedia({video:true})` and record the rejection name and elapsed time.
5. Repeat as a control without opening the link, and compare with a normal Safari tab on the same origin.

This microphone step belongs only to a separate platform-reproduction fixture. **TruckVision 360 must not request microphone access merely to reproduce or work around this camera issue.** Its production camera flow remains video-only and user-initiated. Do not add a microphone permission dependency, automatic retries, permission bypass, or silent fallback. The reporter's 3/3 reproduction on iPhone 15 Pro Max / iOS 27.2.1 is not an independent TruckVision test.


## Safari 27.3 release check — 2026-12-19

Apple's Safari 27.3 release notes state that Safari 27.3 was released on 2026-12-14 for iOS 27.3 and other Apple platforms. The published resolved-issues list includes several media/WebRTC changes, but does not identify WebKit reports 332895 or 327237 as fixed. Do not infer either permission issue is resolved from the Safari version alone.

- Repeat the full Home Screen PWA permission matrix on iOS 27.3, recording the exact build and whether the site is a standalone web app or a Safari bookmark.
- For bug 332895, keep the microphone-grant + in-app `target="_blank"` sheet + subsequent video-only request sequence in a separate platform fixture. Production TruckVision remains video-only.
- For bug 327237, test cold relaunch separately and record whether a permission prompt recurs. A prompt recurrence is a platform behavior to report, not a reason to bypass explicit user activation.
- Compare both results with a normal Safari tab on the same origin and permission settings.

Sources checked 2026-12-19:
- https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes
- https://bugs.webkit.org/show_bug.cgi?id=332895
- https://bugs.webkit.org/show_bug.cgi?id=327237

This release-note review is not a physical-device test and does not establish whether either WebKit issue reproduces or is fixed on a particular iPhone.


## Safari 27.4 beta watch — 2026-12-19

Apple's release index lists Safari 27.4 beta (20626.2.3), released 2026-12-15. This is a beta build, not a production baseline. Do not treat beta behavior as evidence about the shipping iOS Safari version.

- If a supported test device is deliberately enrolled in the relevant beta program, run the same permission matrix separately and label every result **Safari 27.4 beta** with the exact OS/build. Do not mix beta results with Safari 27.3 production results.
- Recheck WebKit 332895 and 327237 status before each device test. As of this documentation update, the public reports remain the basis for regression coverage; no fix is inferred from the existence of a new beta release.
- Keep production acceptance anchored to the released Safari/iOS build actually deployed on the test device. A passing beta run is exploratory only; a failing beta run does not establish a production regression.

Source checked 2026-12-19: https://developer.apple.com/documentation/safari-release-notes


## Public platform recheck — 2026-12-20

A fresh public-source check on 2026-12-20 still lists both reports as **NEW**:

- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895): the report remains open. Its description records a 3/3 reproduction on iPhone 15 Pro Max / iOS 27.2.1 for the sequence involving microphone permission, dismissing an in-app link sheet, and then requesting camera access. The reported camera request rejects with `NotAllowedError` without showing a prompt; force-quitting the web app clears the condition in the reporter's tests. The report's proposed internal Safari-shell explanation is explicitly unverified static analysis, not an established root cause.
- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237): the report remains open and describes camera/microphone permission being requested again after each cold launch of a Home Screen web app. It is separate from the in-session link-sheet failure in 332895.
- [Safari 27.3 release notes](https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes): released 2026-12-14 (20626.1.17). The published resolved-issues list reviewed on 2026-12-20 does not name either report as fixed. The release includes other Web Apps and media changes, which must not be interpreted as a fix for these permission cases.

No change to the acceptance gate follows from this recheck: production camera access stays video-only and requires a direct user action; no automatic retry or microphone dependency is permitted. A failure remains measurement-blocking. The only claimed recovery is the documented user action of force-quitting and relaunching the PWA, or using a normal Safari tab as a control.

Sources checked 2026-12-20:
- https://bugs.webkit.org/show_bug.cgi?id=332895
- https://bugs.webkit.org/show_bug.cgi?id=327237
- https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes

This is a documentation refresh only. It is not a physical-device reproduction, does not identify the browser's internal root cause, and does not establish that TruckVision 360 has been tested on iPhone.



## Public platform recheck — 2026-12-24

A fresh public-source check on 2026-12-24 confirms that the two relevant Home Screen web-app permission reports are still listed as **NEW**:

- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895), reported 2026-11-23: the report still describes an iOS Home Screen web app where a microphone grant followed by opening and dismissing an in-app `target="_blank"` sheet can cause a later video-only `getUserMedia({video:true})` request to fail with `NotAllowedError` without a visible prompt. The reporter records 3/3 reproductions on iPhone 15 Pro Max / iOS 27.2.1 and recovery after force-quitting the web app. This is the reporter's device result, not a TruckVision test or a confirmed explanation of WebKit internals.
- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237), reported 2026-10-12: the report remains NEW and describes camera/microphone permission being requested again after each cold launch of an iOS Home Screen web app.
- [Safari 27.3 release notes](https://developer.apple.com/documentation/safari-release-notes/safari-27_3_release_notes): the current published resolved-issues list includes several WebRTC/media fixes, including an ImageCapture transient-failure fix, but does not name WebKit 332895 or 327237. Do not infer either permission issue is fixed by the Safari 27.3 release.

No acceptance-gate change follows from this recheck. TruckVision production camera access remains video-only and explicitly user-initiated. Do not add a microphone permission dependency, automatic retries, permission bypass, or silent fallback. A failed request remains measurement-blocking; show an actionable error and require a fresh explicit user action. The reported force-quit/relaunch is a platform recovery experiment, not an app-controlled workaround.

Sources checked 2026-12-24:
- https://bugs.webkit.org/show_bug.cgi?id=332895
- https://bugs.webkit.org/show_bug.cgi?id=327237
- https://developer.apple.com/documentation/safari-release-notes/safari-27_3_release_notes

This is a documentation refresh only. It is not a physical-device reproduction, does not prove a fix or root cause, and does not establish that TruckVision 360 has been tested on an iPhone.
