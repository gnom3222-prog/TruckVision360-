# iPhone Safari / Home Screen camera regression checklist — 2026-12-18

## Scope

This checklist supplements the existing PWA acceptance work with two currently open WebKit reports. It is a test protocol, not a claim that TruckVision 360 has been tested on physical iPhone hardware.

## Public WebKit reports checked on 2026-12-18

- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895), reported 2026-11-23, status NEW, priority P2 / Major when checked. The reporter describes a Home Screen web app where opening and dismissing an in-app `target="_blank"` link sheet is followed by `getUserMedia({video:true})` rejecting with `NotAllowedError` without a permission prompt. The reported workaround is force-quitting and relaunching the web app. This is a reporter's reproduction, not an independently verified TruckVision result.
- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237), reported 2026-10-12, status NEW when checked. The reporter describes camera/microphone permission prompts recurring after each cold launch of an iOS Home Screen web app.

## Required manual test matrix

Run on a physical supported iPhone, recording exact iPhone model, iOS build, Safari version, installation mode, and test date. Do not infer success from desktop browser tests or CI.

1. Open the HTTPS site in Safari; tap the explicit **Start camera** control; verify that the browser permission prompt is user-initiated.
2. Deny permission; verify that no frame can be calibrated, captured, or used for a measurement.
3. Grant permission; verify the active video track, actual video dimensions, and fresh-frame monitor before enabling calibration.
4. Stop the camera; verify all tracks are stopped and measurement state is invalidated.
5. Background the page and return; verify that the previous calibration and frame lock cannot be reused until a fresh frame is observed.
6. Install via **Add to Home Screen** and repeat steps 1–5 after a cold launch. Record whether iOS asks again; repeated prompting is a platform observation, not a reason to weaken the explicit user-action gate.
7. In the installed web app, open and dismiss a `target="_blank"` link, then tap **Start camera**. Record prompt behavior and error name/timing. If the reported silent `NotAllowedError` occurs, stop testing that PWA session; do not loop automatic retries. Force-quit/relaunch only as a documented recovery experiment, then repeat from a fresh session.
8. Repeat in a normal Safari tab as a control using the same origin and permission settings.
9. Verify that every failed, denied, stale, muted, ended, or unavailable stream leaves measurement disabled and displays an actionable message.
10. Verify that camera success does not claim lens identity, optical calibration, distortion correction, correct scale outside the reference plane, or independent measurement verification.

## Acceptance criteria

- `getUserMedia` is invoked only from an explicit user action.
- No automatic retry loop and no permission bypass.
- No measurement is enabled until the video track is live and the freshness monitor confirms distinct recent frames.
- Stream stop, track mute/end, page hidden, orientation change, or camera failure invalidates frame locks and affected calibration/repeatability state.
- A failed PWA permission request gives a clear recovery instruction and does not silently fall back to another camera or accept stale imagery.
- Gate/obstacle measurements remain subject to independent tape/laser checks, coplanarity confirmation, repeatability screening, and stated uncertainty bounds.

## Evidence to attach to a device run

Record the device/OS/browser versions, launch mode (Safari tab or Home Screen app), permission state, action sequence, error name and elapsed time, frame dimensions, whether distinct frames advanced, and screenshots/logs with personal/device identifiers removed. Do not store camera images or device identifiers unless separately justified and explicitly consented.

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
