# Articulated vehicle validation gates

This plan defines evidence required before treating a TruckVision 360 manoeuvre result as usable guidance. It does not certify vehicle safety.

## 1. Input provenance and completeness

Every vehicle dimension must carry:
- value and unit;
- source (measurement, manufacturer specification, or explicitly labelled estimate);
- measurement date and method where applicable;
- uncertainty or tolerance;
- vehicle/configuration identity without publishing VIN or personal data.

Unknown values must remain unknown. A nominal/demo default must never be silently promoted to a measured value.

A clearance result must be marked **indeterminate** when a required dimension, obstacle boundary, articulation limit, or uncertainty bound is absent or invalid.

## 2. Articulated geometry

Validate the tractor and trailer as separate rigid bodies connected at the fifth-wheel/kingpin articulation. The validation fixture must include:
- tractor wheelbase and rear-axle reference;
- fifth-wheel offset relative to the tractor reference;
- kingpin and trailer axle-group geometry;
- independently measured axle spacings for all three trailer axles;
- body overhangs, width, tyre envelopes, cab and mirror envelopes;
- steering and articulation limits with documented provenance.

Do not infer that the three trailer axles share identical spacing, suspension travel, track, or tyre envelope unless the measurements establish it.

## 3. Trajectory and collision validation

For each candidate forward/reverse manoeuvre:
1. propagate tractor pose and trailer articulation using the documented kinematic model;
2. evaluate swept envelopes for every collision-relevant component, not only centreline or axle points;
3. check the full path, including the initial approach and final alignment;
4. refine the integration step near obstacles and high-curvature segments;
5. report minimum clearance, the component and path station that limit it, and the uncertainty assumptions;
6. reject or mark indeterminate any result whose numerical resolution or input uncertainty is not bounded.

A finite set of sampled poses is not proof of continuous collision freedom. Tests should include adversarial cases between sample points and convergence checks under step-size refinement.

## 4. Manoeuvre recommendation

Compare left/right approach and forward/reverse candidates only when they use the same validated vehicle and site inputs. Explain:
- selected side and direction;
- first steering/positioning action;
- limiting vehicle component and obstacle;
- minimum predicted clearance and uncertainty;
- rejected alternatives and their limiting reason.

If candidates are equivalent within uncertainty, or their ranking changes under allowed parameter variation, return **no stable preference** rather than a confident side recommendation.

## 5. Camera measurement and gate geometry

Camera permission must follow an explicit user gesture. Camera-derived measurements must retain calibration method, reference scale, image orientation, and uncertainty. Perspective correction requires a suitable calibration geometry; a single uncalibrated image must not be presented as a reliable metric measurement.

Represent gate posts and lintel independently. An unconfirmed lintel must not be interpreted as absent or as free vertical clearance. Incomplete gate geometry must produce a visible warning and prevent a positive clearance assertion.

## 6. Required automated test groups

- missing/invalid dimensions fail closed;
- each of the three trailer axle locations and envelopes affect the swept path;
- cab, mirrors, tyres, body and trailer overhang are collision checked;
- forward and reverse articulation cases, including near-limit cases;
- left/right recommendation stability under parameter bounds;
- between-sample obstacle and step-size convergence tests;
- gate posts remain represented when lintel data is incomplete;
- camera denial, unavailable device, backgrounding and orientation change;
- uncertainty propagation and explicit indeterminate outcomes;
- PWA offline/update behaviour without stale measurement state.

## 7. Physical validation required

Automated tests do not replace:
- verified Volvo FH and trailer dimensions;
- controlled, low-speed site trials with a qualified spotter;
- independent clearance measurements;
- comparison of predicted and observed articulation and swept envelopes;
- documented acceptance tolerances.

Until those trials are completed, outputs are advisory and must not be described as a safety guarantee.
