# Three-axle semi-trailer dynamics — evidence and modelling boundary

Checked: 2027-01-01

## Why axle count alone is not a dynamics model

A three-axle group may use fixed axles, passive self-steering axles, command-steered axles, or a liftable axle. These arrangements are not interchangeable. The tractor's 4x2 designation describes the tractor drive/axle layout; it does not identify any of the semi-trailer's axle steering or suspension mechanisms.

The current TruckVision low-speed articulated model must therefore continue to report its explicit limitation: three geometric axle centres do not imply three independently modelled yaw constraints, tyre forces, or steering actuators. Do not mark the dynamics as safety-grade based on geometry-only tests.

## Evidence relevant to model scope

1. NZ Transport Agency research report 347, *Characterising pavement surface damage caused by tyre scuffing forces*, section 2.4, describes passive self-steering axles as responding to tyre/pavement lateral force through a trailing steering geometry. It also discusses centring mechanisms and reverse-locking mechanisms. This means a self-steering axle cannot be represented safely by an arbitrary constant steering angle; its response depends on mechanism, force, and whether it is locked.
   Source: https://www.nzta.govt.nz/assets/resources/research/reports/347/docs/347.pdf

2. Liu and Caroux, SAE 2011-01-2153, *Steer Laws for Steerable Trailer Axles to Reduce Tire Wear*, investigates three-axle trailer tyre slip and derives steering laws for particular axle configurations. It explicitly treats axle configuration and vehicle speed as relevant. This supports keeping configuration-specific assumptions separate rather than applying one generic tridem rule.
   Source: https://doi.org/10.4271/2011-01-2153

3. Odhams et al., *Active steering of a tractor–semi-trailer*, Proceedings of the Institution of Mechanical Engineers, Part D (2011), describes a research vehicle with three independently actuated trailer steering axles. Its results are evidence for the potential of a specific active-steering architecture, not evidence that a conventional trailer has such a system.
   Source: https://doi.org/10.1177/0954407010395680

## Required configuration evidence before adding dynamics

For the actual trailer, record and independently verify:

- manufacturer, model, VIN/build identity, and axle-group type;
- each axle's fixed / passive self-steering / command-steered status;
- self-steering trail, centring spring/damper characteristics, stops, and reverse-lock behaviour where applicable;
- whether any axle is liftable, and the permitted operating state during the manoeuvre;
- axle positions and track measured from a common trailer datum;
- tyre size, dual/single configuration, loaded radius, pressure and load state;
- suspension type, loaded ride height, travel limits, and relevant compliance;
- articulation angle, speed, direction, and wheel/axle steering observations during controlled low-speed tests.

Unknown values must remain unknown. Do not substitute generic manufacturer values, infer trailer details from the Volvo FH tractor, or silently use a fixed-axle model when the configuration is unverified.

## Staged implementation and validation plan

1. Keep the existing geometry-only / equivalent-axle kinematic model explicitly labelled as a diagnostic approximation.
2. Add a configuration adapter only after the actual axle mechanism is evidenced. It should distinguish fixed, passive self-steering, command-steered, and liftable states, including reverse lock state.
3. For passive steering, identify and validate the mechanism's measured force/steer or empirically measured articulation/steer response over the intended low-speed range. Do not invent stiffness, trail, damping, or lock parameters.
4. For command steering, require documented actuator geometry/control law and measured steering limits and response.
5. Validate each axle's path, tyre slip/scrub proxy, and swept envelope against instrumented closed-site manoeuvres in forward and reverse, at representative loading and suspension states.
6. Propagate measurement and model uncertainty. If configuration provenance, operating state, or validation coverage is incomplete, fail closed: show a diagnostic estimate, suppress any safety claim, and require a human spotter / independent clearance check.

## Scope of current tests

Synthetic geometry, integration-convergence, and swept-envelope regression tests can establish mathematical properties of the implemented approximation. They do not establish the trailer's actual axle mechanism, tyre forces, suspension compliance, continuous collision freedom, or safe operation. Physical validation remains outstanding.

No runtime parameters are changed by this evidence note. No changes are made to voice.js or the voice assistant.
