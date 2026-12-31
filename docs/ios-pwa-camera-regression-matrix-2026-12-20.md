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


## Speech synthesis / media-capture regression to include in device tests (2026-12-21)

WebKit Bugzilla [#218815](https://bugs.webkit.org/show_bug.cgi?id=218815) is currently marked RESOLVED FIXED. However, comments added in September–November 2026 report renewed reproduction on iOS 27.0/27.0.1/27.2: invoking `speechSynthesis.speak()` while a getUserMedia capture is active may mute microphone and video tracks, with no subsequent `unmute` event. Comment 30 records WebKit commit `326042@main` (2026-11-07); comment 31 (2026-11-17) says Safari 27.3 beta 2 did not contain that change at the time. This history does not establish which later shipping iOS builds include the fix.

For TruckVision, add a separate device regression scenario: start video-only gate capture, record track `mute`/`unmute`/`ended`, invoke the existing voice assistant's speech output without changing its implementation, and verify whether the video track continues delivering fresh frames. If the track mutes or frame freshness stops, stop capture, invalidate calibration and pending measurements, and require an explicit user-driven camera restart. Do not silently retry or infer recovery from permission state. Keep this scenario separate from the #332895 permission-dialog test.

This is a compatibility test requirement, not a request to modify `voice.js`; no voice implementation change is authorized by this finding alone. Sources: WebKit Bugzilla #218815 comments 24–31, especially the 2026-11-06 device reports and 2026-11-17 release-branch note.


## Clarification after checking Safari 27.4 beta notes (2026-12-21)

The Safari 27.4 beta notes (released 2026-12-15, build 20626.2.3) list a WebRTC fix for remote tracks remaining muted / remote video staying at HAVE_NOTHING after rollback of an initial offer during perfect negotiation (192594236). That is a distinct WebRTC negotiation issue; the notes do not name Bugzilla #218815 or its speech-synthesis / local getUserMedia capture regression. Do not treat the listed WebRTC fix as evidence that the speech-synthesis regression is fixed in iOS 27.4 beta.

WebKit's #218815 history records commit 326042@main on 2026-11-07. The commit changes speech synthesis to use an auxiliary audio session so speech can mix with an active PlayAndRecord capture session. Later reports on iOS 27.0–27.2 still describe track muting, and the 2026-11-17 comment says Safari 27.3 beta 2 did not contain the change at that time. The exact shipping iOS build containing this commit is not established by the public release notes reviewed here. Keep the device regression test until verified on the target build.

Sources: https://developer.apple.com/documentation/safari-release-notes/safari-27_4-release-notes.md ; https://bugs.webkit.org/show_bug.cgi?id=218815 ; https://chromium.googlesource.com/external/github.com/WebKit/webkit/+/561aa7408385d87cc4b59ea8874783d1964f8118


## WebKit permission issue status recheck (2026-12-21)

The public Bugzilla pages were re-opened on 2026-12-21. WebKit #332895 still shows status NEW; its page retains the 2026-11-23 report and the iPhone 15 Pro Max / iOS 27.2.1 reproduction details. The report's three test-arm runs and one control run are reporter-supplied evidence, not an independent TruckVision device test.

WebKit #327237 also still shows status NEW. Its report describes permission prompting again after each cold launch of a Home Screen web app on iPhone 14 / iOS 26.6.2. No newer public comments or resolution were visible on the page at this check.

Keep the two cases separate: #332895 concerns a silent denial after dismissing an in-app link sheet; #327237 concerns permission persistence across cold launches. Do not use a permission-state query or a prior grant as proof that a camera stream can start. Continue to require an explicit user action, handle the actual `getUserMedia()` result, and invalidate measurement state whenever capture cannot be established.

Sources checked 2026-12-21: https://bugs.webkit.org/show_bug.cgi?id=332895 ; https://bugs.webkit.org/show_bug.cgi?id=327237 .


## iOS 27.3.1 and WebKit status recheck (2026-12-22)

Apple lists iOS 27.3.1 (24C101) as released on 2026-12-21. The published iOS/iPadOS 27.3.1 security note describes a certificate-validation fix; it does not identify a camera-permission or getUserMedia lifecycle fix. Do not infer that the WebKit PWA permission reports below are resolved by this point release. Sources: https://developer.apple.com/news/releases/release-20261221k/ and https://support.apple.com/en-la/150281.

The WebKit Bugzilla reports were checked again on 2026-12-22:
- [#332895](https://bugs.webkit.org/show_bug.cgi?id=332895) remains a reported Home Screen web-app case where dismissing an in-app link sheet can be followed by a silent NotAllowedError on a later camera request. Its reported device reproduction is not a TruckVision test.
- [#327237](https://bugs.webkit.org/show_bug.cgi?id=327237) remains a report that camera/microphone permission is requested again after each cold launch of a Home Screen web app. Treat this separately from the silent-denial scenario.
- [#218815](https://bugs.webkit.org/show_bug.cgi?id=218815) is displayed as RESOLVED FIXED, and WebKit commit [326042@main](https://commits.webkit.org/326042@main) landed on 2026-11-07 to move speech synthesis to an auxiliary audio session. However, Bugzilla comments 24–27 describe renewed track muting on iOS 27.0–27.2, including video capture, and comment 31 says the fix was absent from Safari 27.3 beta 2 at that time. The exact iOS shipping build containing the change is not established by the sources checked here.

Add a distinct device test on the target iPhone: start video-only capture, record mute, unmute, ended, and fresh-frame progression, invoke the existing assistant's speech output, then verify capture continuity. On mute/end/stale frames, invalidate calibration and pending measurements and require a new explicit user action to restart. This is a compatibility test only; do not modify voice.js or claim that the regression occurs on every device.

The iOS 27.3.1 release is not the same evidence as Safari 27.3.1 for macOS. The Apple security note for Safari 27.3.1 describes macOS availability and a Private Relay-related WebKit fix, not an iOS camera fix. Source: https://support.apple.com/en-us/150293.

This update is documentation-only. It does not replace the required Safari-tab and installed-PWA tests on the physical iPhone 17 Pro Max, and it does not validate optical measurements or manoeuvre safety.

## Public WebKit / Safari status recheck (2026-12-23)

The public WebKit Bugzilla pages were checked again on 2026-12-23:

- [#332895](https://bugs.webkit.org/show_bug.cgi?id=332895) is still displayed as **NEW**. The report remains the distinct in-session case: after a Home Screen app opens and dismisses an in-app external-link sheet, a later video-only `getUserMedia()` may reject with `NotAllowedError` without presenting a prompt. The reported iPhone 15 Pro Max / iOS 27.2.1 runs are reporter evidence, not a TruckVision reproduction.
- [#327237](https://bugs.webkit.org/show_bug.cgi?id=327237) is still displayed as **NEW**. Its cold-launch permission re-prompt behavior remains separate from #332895. The page's latest visible modification is 2026-12-20; no resolution is shown.
- Apple's [Safari 27.3 release notes](https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes) identify a 2026-12-14 release and several WebRTC/media fixes, but do not name either #332895 or #327237. This release-note absence is not proof about every iOS build, and the 27.4 beta must not be used as production acceptance evidence.

No application workaround can guarantee that iOS will display a permission prompt or preserve a Home Screen PWA grant. Keep camera start tied to an explicit user gesture, request video only, surface the actual rejection, do not loop/retry automatically, and keep measurements blocked until a fresh frame is observed. For #332895, force-close/relaunch and normal Safari-tab testing remain user-driven diagnostic paths, not guaranteed repairs. For #327237, record whether the prompt recurs on each cold launch rather than trying to bypass the platform permission model.

This is a public-source documentation refresh only. No physical iPhone test was performed in this update. The Safari-tab and installed-PWA acceptance gate remains open for the target device, including a separate speech-synthesis/video-track continuity test; `voice.js` remains out of scope.

Sources checked 2026-12-23: https://bugs.webkit.org/show_bug.cgi?id=332895 ; https://bugs.webkit.org/show_bug.cgi?id=327237 ; https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes.


## iOS 27.4 beta 1 v2 / WebKit status recheck (2026-12-23)

Apple's developer release feed lists **iOS 27.4 beta 1 v2 (24D5036l), released 2026-12-22**. This is a beta build and is not production acceptance evidence. The public Safari 27.3 release notes (released 2026-12-14) list media/WebRTC fixes, but do not identify WebKit #332895 or #327237 as fixed. The release-note index alone does not establish whether the 27.4 beta contains a relevant unlisted implementation change.

The WebKit Bugzilla pages were opened again on 2026-12-23:
- [#332895](https://bugs.webkit.org/show_bug.cgi?id=332895) remains **NEW**. Its reported failure is specifically a silent NotAllowedError after dismissing an in-app external-link sheet in an installed Home Screen web app. The iPhone 15 Pro Max / iOS 27.2.1 reproduction belongs to the reporter, not TruckVision.
- [#327237](https://bugs.webkit.org/show_bug.cgi?id=327237) remains **NEW**. It describes a permission prompt recurring after each cold launch of an installed Home Screen web app. This is distinct from #332895.
- [#218815](https://bugs.webkit.org/show_bug.cgi?id=218815) is shown as **RESOLVED FIXED**. Its history includes WebKit commit 326042@main (2026-11-07), while later comments report iOS 27 capture muting. Public evidence checked here does not establish which exact production iOS build contains the fix or prove behavior on the target iPhone.

Acceptance remains unchanged: run Safari-tab and installed-PWA tests separately on the physical target device; record exact iOS build, prompt behavior, getUserMedia() error, track mute/unmute/ended, and fresh-frame progression. Include the separate speech-output/video-capture continuity test. Never infer success from a prior permission grant or the beta version number. On failure, keep measurements blocked, invalidate calibration, and require an explicit user-driven restart. No automatic retry loop or permission bypass is acceptable.

This is a public-source documentation update only. No physical iPhone test, optical calibration, or vehicle manoeuvre validation was performed. voice.js remains unchanged.

Sources checked 2026-12-23: https://developer.apple.com/news/releases/release-20261222f/ ; https://developer.apple.com/documentation/safari-release-notes/safari-27_3-release-notes ; https://bugs.webkit.org/show_bug.cgi?id=332895 ; https://bugs.webkit.org/show_bug.cgi?id=327237 ; https://bugs.webkit.org/show_bug.cgi?id=218815 .


## Apple production-release feed recheck (2026-12-23)

Apple's public release feed lists **iOS 27.3.1 (24C101), released 2026-12-21**, and **iOS 27.4 beta 1 v2 (24D5036l), released 2026-12-22**. Safari's release-note index separately lists Safari 27.3 (2026-12-14) and Safari 27.4 beta (2026-12-15). Do not conflate the Safari release-note version/build with the iOS build number, and do not treat the beta as production acceptance evidence.

The release feed and Safari release-note index do not establish that either WebKit #332895 or #327237 is fixed in iOS 27.3.1. Both public Bugzilla reports remain the acceptance scenarios described above; verify their status again before device sign-off. No behavior on the target iPhone is inferred from release dates or version numbers.

Sources checked 2026-12-23: https://developer.apple.com/news/releases/?id=04282025e ; https://developer.apple.com/documentation/safari-release-notes/ .


## Public WebKit status recheck (2026-12-29)

Checked the public WebKit reports again on 2026-12-29:

- [#327237](https://bugs.webkit.org/show_bug.cgi?id=327237) remains **NEW**. A comment dated 2026-12-28 reports a repeated permission prompt on cold launches of an installed Home Screen web app. This is reporter evidence, not a TruckVision device reproduction.
- [#332895](https://bugs.webkit.org/show_bug.cgi?id=332895) remains **NEW**. The report describes a silent `NotAllowedError` after opening and dismissing an in-app external-link sheet. This is distinct from the cold-launch re-prompt case.
- The current W3C Media Capture and Streams draft notes that a `granted` permission state does not guarantee that `getUserMedia()` will succeed. TruckVision must therefore handle the actual promise result and the resulting live track state rather than treating a permission query as proof of capture.

Acceptance remains unchanged: explicit user gesture, video-only request, no automatic retry loop, immediate invalidation of calibration and pending measurements when the stream stops or frames become stale, and separate physical-device tests in Safari and installed Home Screen PWA. Record the exact iPhone model and iOS build. Include the link-sheet regression and the existing voice-output/video-track continuity test without changing `voice.js`. No physical iPhone test was performed as part of this public-source recheck.


## Update — 2026-12-31: current WebKit permission findings

Rechecked the public WebKit reports on 2026-12-31:

- [#327237](https://bugs.webkit.org/show_bug.cgi?id=327237), reported 2026-10-12 and updated with comments on 2026-12-25 and 2026-12-28: Home Screen web-app camera/microphone grants may be requested again after every cold launch. Treat a new prompt as a platform behavior, not as evidence that the previous grant was lost by application code.
- [#332895](https://bugs.webkit.org/show_bug.cgi?id=332895), reported 2026-11-23: after an in-app target=_blank sheet is opened and dismissed, a later getUserMedia() request may reject immediately with NotAllowedError and no prompt until the standalone app is force-quit. Do not open external links from the active measurement flow; this is a mitigation, not a fix or guarantee.
- [#337957](https://bugs.webkit.org/show_bug.cgi?id=337957), filed 2026-12-30: related repeated permission behavior for Motion/Orientation in Home Screen web apps. Do not make camera measurement depend on motion/orientation permission being persistent.

### Required application behavior

1. Request camera access only from the explicit Включить камеру user action and on the secure HTTPS origin.
2. Treat getUserMedia() rejection, missing video track, ended track, zero video dimensions, playback failure, or stale frames as a failed camera session. Do not silently retry or infer success from Permissions API state.
3. Keep all measurements and calibration unavailable until a live video frame has been observed and the existing freshness gate passes.
4. On NotAllowedError in standalone mode, show a clear recovery message: close the Home Screen app fully and relaunch; if the failure persists, open the same HTTPS origin in Safari and use its site camera setting. State that recovery is not guaranteed.
5. Stop every media track and invalidate pending measurements when the user stops the camera, the page is hidden/suspended, the stream ends, or frame freshness fails.
6. Record device model, exact iOS build, browser mode, and observed result for each physical test. Automated tests cannot reproduce the iOS permission UI or certify device behavior.

The W3C Media Capture and Streams specification notes that a granted permission state does not guarantee that getUserMedia() succeeds: https://www.w3.org/TR/mediacapture-streams/.
