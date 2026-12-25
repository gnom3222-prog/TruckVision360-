# iOS speech synthesis and camera-capture regression audit

Audit date: 2026-12-25
Audited main HEAD: `5c4c752565792cc6b49c704fdb61cd10aed2d56b`
Scope: Safari tab and Home Screen PWA; no changes to `voice.js`.

## Current public WebKit evidence

- [WebKit #218815](https://bugs.webkit.org/show_bug.cgi?id=218815) was reopened on 2026-11-06 after reports that `speechSynthesis.speak()` can interrupt active `getUserMedia()` capture on iOS 27. Reports dated 2026-11-03 and 2026-11-06 describe audio/video tracks firing `mute`, remaining `live`, and video delivery dropping to zero frames. The reporter states the regression was reproducible in Safari, Chrome for iOS, and a WKWebView on multiple iPhone models.
- WebKit change 326042@main landed on 2026-11-07. A follow-up comment dated 2026-11-17 reports Safari 27.3 beta 2 did not include the change. The public bug record does not establish which shipping iOS/Safari build contains the fix.
- [WebKit #332895](https://bugs.webkit.org/show_bug.cgi?id=332895), reported 2026-11-23, describes a Home Screen web app where a subsequent camera `getUserMedia({video:true})` rejects quickly with `NotAllowedError` and no prompt after an external `target=_blank` in-app sheet is opened and dismissed.
- [WebKit #327237](https://bugs.webkit.org/show_bug.cgi?id=327237) reports repeated camera/microphone permission prompts on cold launches of Home Screen web apps.

These reports are device/OS-specific observations, not proof that every iPhone or release is affected. Check the linked issue histories before each hardware test.

## Required TruckVision behavior

1. Keep camera acquisition behind the existing explicit user action and browser permission UI.
2. Never treat `track.readyState === "live"`, permission state `granted`, or nonzero video dimensions as proof that frames are arriving.
3. Keep measurements locked until the freshness monitor observes distinct, recent frames using a monotonic clock.
4. On video-track `mute`, stale frame IDs/timestamps, page hide, `ended`, or camera request failure, invalidate the measurement session and calibration. Do not silently retain the last measurement.
5. After speech synthesis, do not assume an `unmute` event will arrive. Require fresh frame evidence; if the stream does not recover, require an explicit operator stop and new camera-start action. Do not loop permission requests.
6. Do not modify `voice.js` as a workaround without a separate compatibility requirement and regression tests. The camera must fail closed even when the voice subsystem causes or coincides with a capture interruption.

## Physical-device test matrix

Run each case separately in a normal Safari tab and an installed Home Screen PWA. Record exact device, iOS build, Safari/WebKit build, display mode, permission prompt, exception name, track `readyState`/`muted`, frame IDs, monotonic frame timestamps, and time to recovery.

- Camera start from a visible page after a direct tap; verify rear-facing request and distinct frames.
- Start a short voice-assistant utterance while the camera is active; verify whether the video track mutes or frame IDs stop advancing.
- End speech; verify that measurements remain locked until distinct fresh frames return.
- If no recovery occurs, stop all tracks, then use a new explicit camera-start tap; verify the permission/error path and new frame sequence.
- Background and foreground the page; verify stale-frame invalidation and explicit restart behavior.
- In the PWA, open and dismiss an external `target=_blank` link sheet, then explicitly start the camera again; record whether `NotAllowedError` occurs without a prompt.
- Force-quit and cold-launch the PWA; record whether permission is requested again.

## Acceptance boundary

A passing automated test can validate state-machine behavior and fail-closed handling, but cannot establish iOS device behavior. A fresh callback sequence proves frame delivery only; it does not prove that the image is non-black, optically undistorted, correctly calibrated, or metrically accurate. No physical iPhone test is claimed by this document.

No changes to vehicle physics, planner, safety approval, or `voice.js` are made by this audit.
