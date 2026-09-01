# Fixed-Lag Innovation MPC Shadow — Deterministic Same-Input Isolation

## 1. Frozen plan and scope

This result executes:

```text
docs/plans/FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md
```

No new SITL bag was generated. The validation uses only the previously frozen clean-commit smoke evidence:

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

Original bag provenance remains:

```text
commit = f2fd5f82ba4032096642c0db63b1997dd66f87da
dirty  = false
```

Ground Truth is not read by the same-input evaluator.

## 2. Validation architecture

A ROS-free helper owns three independent `RelativeMpcController` objects:

```text
production_only_controller
production_with_shadow_controller
shadow_controller
```

For every recorded non-terminal control cycle, both production chains receive the exact same reconstructed production Relative-MPC input. Their production previous-control histories are initialized independently at zero and propagated independently from their own production results.

Only after both production solves complete does the third controller receive a copied input whose current relative velocity is replaced by the recorded fixed-lag shadow candidate. Thus a hidden shared solver/warm-start/previous-control dependency would appear as a later production A/B mismatch.

The helper is validation-only and is not linked into the production node.

## 3. Normal same-input replay

Frozen tolerance:

```text
production first-control equality tolerance = 1e-12 m/s^2
production previous-control equality tolerance = 1e-12 m/s^2
status/success/active-constraint/reset decisions = exact
```

### static seed1 shadow — 600 cycles

```text
production_success_mismatch_count                  = 0
production_status_mismatch_count                   = 0
production_first_control_max_abs_error_mps2        = 0.0
production_first_control_mismatch_count            = 0
production_active_constraint_mismatch_count        = 0
production_previous_control_max_abs_error_mps2     = 0.0
production_previous_control_mismatch_count         = 0
production_reset_decision_mismatch_count           = 0
same_input_isolation_pass                          = true
```

### rollpitch seed1 shadow — 600 cycles

```text
production_success_mismatch_count                  = 0
production_status_mismatch_count                   = 0
production_first_control_max_abs_error_mps2        = 0.0
production_first_control_mismatch_count            = 0
production_active_constraint_mismatch_count        = 0
production_previous_control_max_abs_error_mps2     = 0.0
production_previous_control_mismatch_count         = 0
production_reset_decision_mismatch_count           = 0
same_input_isolation_pass                          = true
```

The production-only and production+shadow chains are therefore exactly identical on all 1200 frozen same-input cycles.

## 4. Shadow-only failure injection

The pre-registered synthetic failure is injected only into the shadow input at zero-based replay index:

```text
200
```

The injected shadow input sets only:

```text
shadow_input.relative_state.x = NaN
```

after both production solves have already completed.

Result on static seed1:

```text
injected_shadow_failure_flag_count                 = 1
injected_cycle_shadow_success                      = false
injected_cycle_shadow_reset                        = true
post_injection_shadow_recovered                    = true
production_normal_vs_injected_mismatch_count       = 0
production_normal_vs_injected_max_abs_error_mps2   = 0.0
injected_same_input_isolation_pass                 = true
diagnostic_shadow_reset_count                      = 1
diagnostic_shadow_success_count                    = 599
shadow_failure_injection_pass                      = true
```

Thus a forced shadow failure/reset does not perturb production solver state, production previous-control propagation, production status, or later production outputs.

## 5. Runtime strict replay retained

The unchanged smoke bags were re-evaluated with the runtime strict evaluator after same-input validation:

```text
static candidate strict match     = 600/600
rollpitch candidate strict match  = 600/600
static shadow first-control error = 0.0 m/s^2
rollpitch shadow first-control error = 0.0 m/s^2
shadow solve/nonfinite/contract failures = 0
Ground Truth runtime usage = none
future horizontal twist usage = none
```

This independently confirms that the runtime history/reconstruction and shadow solver telemetry correspond to the frozen offline reconstruction.

## 6. Static state-machine/setpoint isolation contract

Existing source/data-flow tests continue to verify that the production node's shadow function contains no write to:

```text
production acceleration/velocity/position setters
transition_to(...)
relative_mpc_result_
last_relative_mpc_control_xy_
relative_mpc_fallback_count_
Landing Window/state-machine members
```

The same-input stage did not modify the production node.

## 7. Regression

Fresh full-workspace regression after adding the validation-only helper/evaluator/tests:

```text
483 tests, 0 errors, 0 failures, 0 skipped
```

`git diff --check` also passes.

## 8. Conclusion

All pre-registered exact gates pass. The frozen conclusion is:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS
```

This resolves the ambiguity from the earlier independent closed-loop A/B smoke: exact numeric equality is now established under truly identical production inputs, while the original SITL smoke still provides runtime Safety/Planar and strict telemetry evidence.

This result authorizes only a separately planned resumption of dynamic `combined/rigid_body_motion` **safe-altitude shadow validation**. It does not authorize shadow command authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
