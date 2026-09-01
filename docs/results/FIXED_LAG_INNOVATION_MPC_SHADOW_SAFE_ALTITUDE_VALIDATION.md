# Fixed-Lag Innovation MPC Shadow — Safe-Altitude Validation Result

## 1. Scope and frozen provenance

This result closes the validation stage pre-registered in:

```text
docs/plans/FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md
```

Formal smoke SITL bags were generated from clean commit:

```text
f2fd5f82ba4032096642c0db63b1997dd66f87da
```

with `git_dirty=false` recorded by the runner. The frozen controller configuration remained:

```text
environment                    = marine
tracking mode                  = PREDICTION_INFORMED_REFERENCE_MPC
prediction reference lookahead= 0.45 s
velocity feedforward gain      = 0.25
rendezvous altitude            = 7.0 m PX4 local altitude
relative descent               = disabled
final descent                  = disabled
NAV_LAND                       = disabled
automatic Disarm               = disabled
```

The shadow-enabled run differed from its paired baseline only by:

```text
--enable-fixed-lag-innovation-mpc-shadow
```

No history coefficient, bin boundary, seed, safety threshold, Landing Window threshold, or MPC parameter was changed after observing the result.

## 2. Executed smoke matrix

The pre-registered smoke stage generated exactly four bags:

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_baseline/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_baseline/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

Online evaluator summary:

| Scenario | Variant | Safety | Planar Board | Unsafe descent/contact |
|---|---|---:|---:|---:|
| static seed1 | baseline | PASS | PASS | 0 |
| static seed1 | shadow | PASS | PASS | 0 |
| rollpitch seed1 | baseline | PASS | PASS | 0 |
| rollpitch seed1 | shadow | PASS | PASS | 0 |

Both paired runs therefore retained the expected safe-altitude state-machine boundary.

## 3. Strict shadow replay

The first invocation of the newly added offline strict evaluator exposed a validation-tooling serialization defect: `acceleration_valid` is read by the existing C++ Relative-MPC helper as `int`, while the Python evaluator originally serialized it as the token `1.0/0.0`. C++ integer extraction consumed only the integer prefix and shifted the remaining row fields. The SITL bags, runtime shadow telemetry, online controller, frozen model, and thresholds were not changed.

The evaluator was corrected to serialize the helper flag as the exact integer token `1/0`, and a regression contract test was added. Re-evaluation of the unchanged formal smoke bags produced:

### static seed1 shadow

```text
record_count                                      = 600
candidate_strict_match_count                      = 600
candidate_max_abs_error                           = 1.3877787807814457e-17
sequence_errors                                   = 0
schema_flag_errors                                = 0
candidate_fallback_mismatches                     = 0
candidate_count_mismatches                        = 0
production_state_pair_mismatches                  = 0
shadow_helper_row_count                           = 600
shadow_control_max_abs_error_mps2                 = 0.0
shadow_control_mismatches                         = 0
shadow_success_status_mismatches                  = 0
shadow_solve_nonfinite_contract_failure_count     = 0
ground_truth_runtime_usage                        = none
future_horizontal_twist_usage                     = none
strict_replay_pass                                = true
```

### rollpitch seed1 shadow

```text
record_count                                      = 600
candidate_strict_match_count                      = 600
candidate_max_abs_error                           = 5.551115123125783e-17
sequence_errors                                   = 0
schema_flag_errors                                = 0
candidate_fallback_mismatches                     = 0
candidate_count_mismatches                        = 0
production_state_pair_mismatches                  = 0
shadow_helper_row_count                           = 600
shadow_control_max_abs_error_mps2                 = 0.0
shadow_control_mismatches                         = 0
shadow_success_status_mismatches                  = 0
shadow_solve_nonfinite_contract_failure_count     = 0
ground_truth_runtime_usage                        = none
future_horizontal_twist_usage                     = none
strict_replay_pass                                = true
```

Thus the runtime causal history, reconstruction, independent previous-control chain, and independent shadow Relative-MPC solve are strictly replayable on both smoke bags.

## 4. Pre-registered paired command/state-isolation gate

The pre-registered plan required paired baseline/shadow production command values to be exactly equal under an unambiguous logical-cycle pairing. The paired comparator used the first 400 production trajectory-setpoint cycles after the first `WAIT_LANDING_WINDOW` observation.

Observed result:

| Metric | static seed1 | rollpitch seed1 |
|---|---:|---:|
| baseline formal setpoints | 400 | 400 |
| shadow formal setpoints | 400 | 400 |
| collapsed state sequence equal | PASS | PASS |
| Relative-MPC status sequence equal | PASS | PASS |
| setpoint value mismatches | 400/400 | 400/400 |
| setpoint max absolute difference | 0.2597467 | 0.9903886 |
| Relative-MPC control mismatches | 400 | 399 |
| fallback-count sequence equal | FAIL | PASS |
| paired isolation gate | FAIL | FAIL |

Further timing diagnosis showed that the two independent closed-loop SITL executions did not provide a common deterministic production-input clock window:

```text
static first formal PX4 setpoint timestamp:
  baseline = 26.116 s
  shadow   = 25.056 s
  offset   = -1.060 s

rollpitch first formal PX4 setpoint timestamp:
  baseline = 25.016 s
  shadow   = 24.684 s
  offset   = -0.332 s
```

Within the registered 400-cycle formal windows there were zero common PX4 setpoint timestamps for both scenario pairs. Testing only for diagnosis, not promotion, showed that integer cycle shifts from `-5` through `+5` did not establish exact production-value equality. Therefore there is no unambiguous same-input logical pairing between the two independent closed-loop executions.

The plan explicitly states that if paired cycles cannot be established without ambiguity, validation fails rather than relaxing the gate. The result is therefore frozen as:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_CROSS_RUN_COMMAND_ISOLATION_NOT_ESTABLISHED
```

This is a validation-method failure, not evidence that the shadow numerical result is written into the production command path. Static source/data-flow contract tests still show that the shadow update contains no production command setter, no state transition, no production MPC state overwrite, and no production fallback-counter write. However, those static contracts plus strict replay are not sufficient to retroactively declare the pre-registered paired closed-loop command-equality gate passed.

## 5. Stage stop condition

Per the frozen plan, failure of either smoke pair's isolation gate stops expansion. Therefore this stage did **not** run:

```text
combined seed1
rigid_body_motion seed1
combined seed2/seed3
rigid_body_motion seed2/seed3
```

No seed was replaced, no tolerance was relaxed, and no shadow usefulness/readiness metric was used to override the failed isolation gate.

## 6. Safety conclusion

The currently supported facts are:

```text
runtime causal reconstruction strict replay     = PASS on static/rollpitch seed1
runtime shadow Relative-MPC strict replay        = PASS on static/rollpitch seed1
shadow solve/nonfinite/contract failures         = 0
Ground Truth runtime leakage                     = 0
future horizontal twist runtime usage            = 0
safe-altitude Safety/Planar smoke                 = 4/4 PASS
cross-run exact production command isolation     = NOT ESTABLISHED
```

Dynamic descent/contact remains prohibited. The shadow is still default-off and diagnostic-only.

## 7. Required next action

The next stage must not repeat independent closed-loop A/B and then attempt post-hoc time alignment. It must first freeze a deterministic **same-input command-isolation validation** design. That design must feed one frozen production-input sequence through a production-only path and a production+independent-shadow path, so both paths consume exactly the same input samples and production solver history. Only an exact same-input comparison can determine whether enabling the independent shadow solve changes production Relative-MPC outputs through shared state or hidden aliasing.

State-machine/setpoint isolation must continue to be covered independently by source/data-flow contracts, while closed-loop SITL is used only for safety/regression and runtime-timing evidence rather than exact cross-run numeric identity.

No command authority or dynamic descent may be considered until this deterministic isolation gap is closed by a separately saved and committed plan.

## 8. Follow-up resolution

The separately frozen deterministic same-input stage subsequently closed this validation-method gap without generating new SITL. On the unchanged static/rollpitch shadow bags, production-only and production+independent-shadow chains were driven by exactly the same reconstructed production MPC inputs for `600 + 600` cycles. Production success/status/active constraints/reset decisions matched exactly, production first-control and propagated previous-control maximum error were both `0.0`, and a shadow-only NaN injection at fixed index `200` caused one shadow reset followed by recovery while production normal-vs-injected mismatch remained `0`.

The follow-up conclusion is:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS
```

Full evidence is frozen in [`FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md`](FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md). This resolves the exact solver/history isolation ambiguity but still does not authorize command authority or dynamic descent/contact.
