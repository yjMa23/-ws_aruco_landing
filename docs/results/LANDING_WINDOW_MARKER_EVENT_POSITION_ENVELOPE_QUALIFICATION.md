# Landing Window Marker-Event Position Envelope Qualification

## 1. Scope

This stage qualified the frozen accepted-marker causal max-envelope position guard using existing frozen Bags only. No production C++/YAML/launch code was changed and no new SITL was generated.

Frozen position candidate:

```text
raw marker max age = 0.20 s
W_env = 0.10 s
e_env(t) = latest causal max of raw marker relative-position error over the previous 0.10 s
horizontal threshold = 0.15 m
T_p grid = {0.10, 0.15, 0.20, 0.25, 0.30} s
```

Frozen velocity evidence inherited from the previous split-channel qualification:

```text
T_v = 0.20 s
history = 0.40 s
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
```

Ground Truth was used only for offline scoring.

## 2. Design result

The envelope successfully bridged the previously observed alternating raw-marker error around the `0.15 m` threshold.

All five pre-registered position dwell candidates hit the frozen PRIMARY augmented horizontal-error false-open and passed the design false-veto gates:

| T_p (s) | mandatory hit | design true-safe false-veto | pass |
|---:|:---:|---:|:---:|
| 0.10 | yes | 0 | PASS |
| 0.15 | yes | 0 | PASS |
| 0.20 | yes | 0 | PASS |
| 0.25 | yes | 0 | PASS |
| 0.30 | yes | 0 | PASS |

Per the pre-registered rule, the largest passing dwell was frozen:

```text
selected T_p = 0.30 s
```

## 3. Held-out position promotion

All six held-out episodes had:

```text
candidate availability = 100%
true-safe position false-veto = 0 / 1050 = 0%
baseline replay contract = PASS
```

However the pre-registered held-out `augmented false-open = 0` gate did not pass because `static_s1_shadow` retained one false-open in the position-only replay. Offline truth attribution shows that event is a relative-speed failure, not a horizontal-position failure. The position-only gate is nevertheless frozen as FAIL because the acceptance rule was defined before observing this result and is not relaxed after the fact.

Therefore:

```text
position promotion = NOT SUPPORTED
```

## 4. Combined replay with frozen velocity guard

The inherited velocity guard removes the static speed false-open and preserves the GT-valid static/rollpitch behavior. Across all six held-out episodes, the combined replay has:

```text
held-out augmented false-open = 0
GT-valid production-open retention = 100%
combined true-safe false-veto = 2 / 1050 = 0.1905%
```

But the PRIMARY NEW rigid replay still produces two later false-opens after the original failures are vetoed:

1. `open_time ~= 1788229566.494 s`
   - GT horizontal error max over 1.00 s: `0.18557 m > 0.15 m`
   - GT relative speed max: `0.12935 m/s`
   - failure: `gt_horizontal_error_exceeded`
2. `open_time ~= 1788229569.144 s`
   - GT horizontal error max: `0.12877 m`
   - GT relative speed max over 1.00 s: `0.19437 m/s > 0.15 m/s`
   - failure: `gt_relative_speed_exceeded`

Thus the combined PRIMARY hard gate is still FAIL.

## 5. Interpretation

The marker-event max-envelope is materially more useful than the direct raw-marker persistence candidate:

- it converts the alternating `~0.14/0.16 m` evidence into persistent causal unsafe evidence;
- it supports the largest pre-registered `T_p=0.30 s` on design with zero design true-safe false-veto;
- it has `100%` held-out availability and zero position-channel true-safe false-veto;
- combined with the frozen velocity guard it leaves zero held-out false-opens and only `0.1905%` combined true-safe false-veto.

Nevertheless, the qualification does **not** pass because the frozen PRIMARY episode still contains later alternating channel false-opens. The result therefore cannot authorize a production or default-off Landing Window shadow implementation yet.

## 6. Frozen conclusion

```text
LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED
```

The positive design evidence is retained diagnostically:

```text
selected design T_p = 0.30 s
W_env = 0.10 s
```

but it has no runtime authority.

## 7. Safety boundary

This stage does not authorize:

- changing the `0.15 m` / `0.15 m/s` Landing Window thresholds;
- changing the `1.00 s` Reactive Window dwell;
- production/shadow integration of the new position guard;
- dynamic shadow seed expansion;
- command authority;
- dynamic descent/contact.

The next highest-value work is an offline causal diagnosis of the two residual PRIMARY false-opens under the combined frozen guards. It must determine whether the remaining horizontal and speed failures share a common timing/state-source mechanism before any new candidate is designed.
