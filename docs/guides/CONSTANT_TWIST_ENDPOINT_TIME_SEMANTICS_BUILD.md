# Constant-Twist Endpoint-Time Semantics — Build & Validation

## 1. Planned artifacts

After this plan/reference/build set is committed, implementation may add:

```text
scripts/diagnose_constant_twist_endpoint_time_semantics.py
src/aruco_precision_landing_cpp/test/test_constant_twist_endpoint_time_semantics.py
```

No production source/config is modified.

## 2. Reuse

Reuse the previous oracle decomposition helpers for:

- O3 ideal-corner + GT-camera construction;
- common origin cohort;
- GT pose interpolation;
- frozen joint solver at `W=0.20 s`;
- deck GT current-velocity scoring.

## 3. New pure helpers

Keep testable helpers for:

```text
average_velocity_from_positions(...)
fit_quadratic_endpoint_velocity(...)
score_reference_errors(...)
classify_endpoint_semantics(...)
```

No runtime ROS subscription or held-out path is added.

## 4. Frozen references and gates

```text
W = 0.20 s
midpoint offset = 0.10 s
midpoint/average RMSE gate = 0.02 m/s
midpoint/average P95 gate = 0.04 m/s
improvement ratio <= 0.50 * current-time RMSE
CA endpoint coverage >= 95%
CA endpoint RMSE <= 0.02 m/s
CA endpoint P95 <= 0.04 m/s
```

O3 reproduction tolerance:

```text
current RMSE/P95 absolute error <= 5e-4 m/s
best lag absolute error <= 0.01 s
```

## 5. Required regressions

At minimum cover:

1. average velocity exact for constant velocity;
2. average velocity equals midpoint velocity under constant acceleration;
3. quadratic endpoint fit exactly recovers constant acceleration endpoint velocity;
4. quadratic fit uses no sample newer than the requested origin;
5. minimum sample/span gates fail closed;
6. reference error scorer boundary behavior;
7. midpoint/average support classification boundary;
8. CA endpoint headroom classification boundary;
9. provenance mismatch conclusion;
10. CLI contains no rigid held-out argument/path.

Register in CTest.

## 6. Execution order

```text
A. targeted regression + git diff --check
B. reconstruct O3 on combined_s1 only
C. verify O3 provenance reproduction
D. score O3 against current / midpoint / average references
E. compute GT quadratic endpoint model-class upper bound
F. apply frozen support gates
G. write result and stop
H. full workspace build/test
I. synchronize docs and commit
```

## 7. Reproduction CLI

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_constant_twist_endpoint_time_semantics.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

## 8. Result boundary

A positive diagnosis permits only a new plan for a constant-acceleration joint image-space endpoint-velocity candidate. It does not permit source promotion, held-out use, controller changes, Landing Window changes or descent/contact.
