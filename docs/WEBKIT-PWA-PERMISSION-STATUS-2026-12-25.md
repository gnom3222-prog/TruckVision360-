# iPhone Home Screen PWA permission status — 2026-12-25

## Public issue recheck

Checked the public WebKit issue pages on 2026-12-25:

- [WebKit 332895](https://bugs.webkit.org/show_bug.cgi?id=332895) remains listed as NEW. Its report describes a Home Screen web app session in which opening and dismissing an in-app `target="_blank"` sheet after a media grant can be followed by a silent `NotAllowedError` on a later `getUserMedia({video:true})` request. The described reproduction and device observations belong to the reporter; they are not a TruckVision test.
- [WebKit 327237](https://bugs.webkit.org/show_bug.cgi?id=327237) remains listed as NEW. Its report describes camera/microphone permission prompts recurring after cold launches of iOS Home Screen web apps.

The public issue status is not proof that every iPhone/iOS build reproduces either issue. No root cause or fix is inferred here.

## TruckVision production requirements

- Request video only; do not request microphone access to reproduce the platform issue.
- Invoke `getUserMedia` only from an explicit user action.
- Do not automatically retry, bypass permission, or silently switch capture devices.
- A rejected, muted, ended, stale, or unavailable stream must keep measurement and calibration disabled.
- Present an actionable error. Any force-quit/relaunch is a user-directed platform recovery experiment, not an app-controlled workaround.

## Required physical-device validation

Repeat the existing [iPhone Safari / Home Screen camera regression checklist](./IOS-PWA-CAMERA-REGRESSION-2026-12-18.md) on a physical supported iPhone. Record the exact device, iOS build, Safari version, launch mode, permission state, error name and timing, video dimensions, and fresh-frame behavior. Compare standalone Home Screen web app and ordinary Safari tab on the same origin.

## Safety boundary

This is a public-source status refresh and test-plan record only. It does not claim that TruckVision 360 was tested on an iPhone, that camera measurements are optically calibrated, or that gate/obstacle dimensions are accurate. Camera measurements still require independent dimensional checks and explicit uncertainty bounds. No vehicle physics, planner, `voice.js`, or voice-assistant code is changed.
