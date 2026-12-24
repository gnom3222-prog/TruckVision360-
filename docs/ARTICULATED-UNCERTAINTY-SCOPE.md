# Scope of articulated-route uncertainty replay

## Current implemented check

`analyzeInitialPoseUncertainty()` performs a fixed-control replay of the supplied route. It evaluates 17 initial-pose scenarios:

- one nominal initial pose;
- all 16 sign combinations of the supplied X/Y position, tractor-heading, and trailer-heading bounds.

The replay uses the recorded gear, steering command, and step distance. It can expose sensitivity to the four supplied initial-pose bounds for that fixed control sequence.

## What a passing replay does not establish

A result with `ok: true` is limited to the scenarios and model inputs actually evaluated. It is not a continuous reachable-set proof and is not a vehicle safety approval.

The current result contract deliberately reports:

- `continuousBoundVerified: false`;
- `replanningIncluded: false`;
- `kinematicParameterUncertaintyIncluded: false`;
- `wheelClearanceEvaluated` separately from body clearance.

The 16 corner combinations are not, by themselves, a proof that every interior combination is bounded for a nonlinear articulated vehicle model. They also do not cover uncertainty in wheelbase, hitch offset, kingpin geometry, individual tridem axle spacing, track, tire envelopes, steering response, road grade, sensor pose, or integration error unless a separate analysis explicitly includes those quantities.

## Required validation before any safety-oriented claim

1. Independently measure and record the tractor, fifth-wheel, kingpin, trailer, three axle stations, track widths, tire envelopes, mirrors, and cab dimensions.
2. Attach a traceable positive uncertainty bound to each measured quantity; reject missing, zero, stale, or out-of-range bounds.
3. Propagate parameter and initial-state uncertainty through the articulated kinematics, including coupling between tractor yaw, trailer yaw, and all three axle positions.
4. Bound the motion between route samples; a finite set of sampled poses is not a continuous swept-volume proof.
5. Include wheel, mirror, cab, chassis, and trailer envelopes, plus obstacle-position and obstacle-heading uncertainty.
6. Compare predictions against measured low-speed manoeuvres on a closed test area, with independent ground-truth position and clearance measurements.
7. Keep recommendation and approval states separate. If any required bound or validation is absent, return an explicitly unverified/blocked result rather than a safety approval.

## Operational wording

Use wording such as “the supplied scenarios passed the configured model checks.” Do not use “safe”, “collision-proof”, or “guaranteed clearance” based only on this replay. A driver must retain direct observation and stop if any measurement, sensor, or model state is uncertain.
