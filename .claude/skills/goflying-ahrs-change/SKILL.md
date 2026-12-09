---
name: goflying-ahrs-change
description: How to change and validate the AHRS math in goflying/ahrs (the Kalman EKF in ahrs_kalman*.go, the SimpleState estimator stratux ships, quaternions, frames and units) without flying. Covers frame and unit conventions, the docs to keep in step, sim/ replay validation, the existing ahrs test suites, and the known failing TestJacobianState (#7). Use whenever a task touches ahrs/, sim/, the AHRSProvider interface, State/Measurement, or asks about attitude accuracy, filter tuning or aerobatic behaviour.
---

# Changing the AHRS math

## Conventions to keep

- Aircraft frame: 1 = nose, 2 = left wing, 3 = up. Earth frame: 1 = east, 2 = north, 3 = up.
  The sensor frame is fixed in the aircraft frame, rotated by quaternion `F`.
- Angles are in **radians** internally. `RollPitchHeading()` and `MagHeading()` return
  **degrees**. `G` is in kt/s, `Deg = Pi/180`.
- `Invalid = 3276.7` marks a missing value. `Measurement.{U,W,S,M}Valid` gates each input group.
- Read `ahrs/docs/KalmanNotes.md` before changing the model, and keep the field comments (units,
  frames) accurate.
- `AHRSProvider`, `State` and `Measurement` are a cross-repo API (stratux, roastbeef). Flag any
  change to them.

## Providers and their tests (pure math, they run anywhere)

Providers (all implement `AHRSProvider`): `SimpleState` (`NewSimpleAHRS`, GPS-primary, the one
upstream stratux ships), `KalmanAHRS` (`NewKalmanAHRS`, `ahrs_kalman_provider.go` wrapping the
`KalmanState` EKF in `ahrs_kalman*.go`) and `INSAHRS` (`NewINSAHRS`, `ahrs_ins.go`, a
gyro-propagated attitude with GPS velocity aiding and adaptive noise).

| File | What it checks |
|---|---|
| `ahrs/quaternions_test.go` | quaternion and rotation helpers |
| `ahrs/ahrs_test.go` | KalmanState prediction and measurement, Jacobians against numerical derivatives |
| `ahrs/ahrs_kalman_provider_test.go` | KalmanAHRS at rest settles on SimpleState's attitude (the daemon contract: sensor quaternion, calibrations, accel sign and scale) |
| `ahrs/ahrs_kalman_aerobatic_test.go` | KalmanAHRS through aerobatic figures with sensor errors: tilt error bounds, recovery, no wrong attitude flagged valid (#4) |
| `ahrs/ahrs_ins_test.go` | the same at-rest contract and aerobatic figures for INSAHRS |

`go test ./ahrs/` takes about 25 s. Coverage is about 84%.

**Known failing:** `TestJacobianState` (#7). The analytic state Jacobian disagrees with the
numerical one in the quaternion blocks (rows and columns 6–9 and 22–25). It fails at every
commit tested back to `aed39df`; older ones don't build with today's toolchain. It is excluded from `make check` by name (`KNOWN_FAILING`). If your change touches
`calcJacobianState`, run it explicitly:
`go test -count=1 -run '^TestJacobianState$' ./ahrs/`. If you fix it, remove it from the
Makefile and close #7.

Diagnosis so far (2026-12-09): the 22–25 block equals, to 6 digits, `I − f fᵀ`, the projection
that `normalize()` applies to the sensor quaternion F inside `Predict`. The analytic Jacobian
leaves it out, and the numerical one sees it. The 6–9 block is probably the same effect, through
the test's own renormalisation of the perturbed E. Whether to project in the test or in
`calcJacobianState` is a modelling decision: projecting in the filter changes the Kalman gains.
Validate it in `sim/` and decide it with the owner, not as a side fix.

`init()` in `ahrs_defs.go` sets `matrix.WhichParMethod = 0`. go.matrix's parallel product has a
data race (#9), and the serial product is bit-identical and faster. Keep it.

## Validate, don't assume

- Add the scenario as a `sim.Situation` (analytic flight in `sim/situationSim.go`, or a CSV replay
  with `sim/situationFromFile.go`), and run it through `sim/ahrs_sim.go`. `sim/index.html` is the
  viewer.
- Compare before and after on the same scenario: roll, pitch and heading error, and convergence
  time. Put the numbers in the issue comment.
- A behaviour only a flight can show (turns, heading, aerobatics) stays open on the issue until
  there is a flight log from I-RVDX. roastbeef's `flight-log-analysis` skill reads those logs.

Then follow the skill `goflying-finish-change`.
