# Joint Visual-Twist Error-Source Oracle Decomposition Theory

## 1. Purpose

Two distinct raw-image estimators reached essentially the same design error floor near `0.15 m/s` while showing zero temporal lag and small reprojection residuals. The purpose of this decomposition is to identify which measured transform in the image-to-world chain dominates the velocity error.

For a board point `p_D`, the recorded runtime projection model is:

```text
p_C(t) = T_C_N^PX4(t) T_N_D(t) p_D
```

where `T_N_D` is the deck pose in local NED and `T_C_N^PX4` comes from mapped-sample-time PX4 UAV pose plus the saved body-camera extrinsic.

The observed pixel is:

```text
u(t) = pi(K, d, p_C(t)) + image / detection error
```

A velocity error can therefore be caused by either the pixel/Board observation term, the camera-motion transform term, or their interaction.

## 2. Ground-Truth coordinate conversion

Gazebo UAV Ground Truth is converted from world ENU / model FLU to local NED / body FRD using the same established project conversion used by existing orientation diagnostics:

```text
q_N_FRD = q_N_ENU * q_ENU_FLU * q_FLU_FRD
p_N = [y_ENU, x_ENU, -z_ENU]
```

The fixed saved camera extrinsic then gives:

```text
T_N_C^GT(t) = T_N_B^GT(t) T_B_C
```

Deck Ground Truth is likewise converted to `T_N_D^GT(t)` using the project's established deck body-frame conversion.

All oracle interpolation is at the raw-image header/sample time.

## 3. B0 baseline

B0 uses real detected board corners and the recorded mapped-time PX4 camera trajectory. This reproduces the prior runtime-observable joint estimator:

```text
{u_real(t_i), T_N_C^PX4(t_i)} -> joint solver -> v_B0
```

The fixed window is `0.20 s`.

## 4. O1: remove camera-motion error

O1 preserves exactly the same real image observations but replaces the camera trajectory:

```text
{u_real(t_i), T_N_C^GT(t_i)} -> joint solver -> v_O1
```

Any material B0→O1 improvement is attributable to removing PX4/sample-time UAV pose compensation error or its interaction with real image noise.

Because deck GT is not used in the solve, the real image/Board observation error remains intact.

## 5. O2: isolate camera-motion error

Generate an ideal corner pixel from physical GT geometry:

```text
u_ideal(t_i)
= pi(K_i, d_i,
     T_C_N^GT(t_i) T_N_D^GT(t_i) p_D)
```

Then deliberately solve these perfect observations with the recorded PX4 camera trajectory:

```text
{u_ideal(t_i), T_N_C^PX4(t_i)} -> joint solver -> v_O2
```

Image/detection noise is absent. Any remaining velocity error is caused by the recorded camera-motion compensation path relative to the physical GT camera motion, plus solver/model approximation.

## 6. O3: numerical/model upper bound

Use ideal GT-consistent pixels and the matching GT camera trajectory:

```text
{u_ideal(t_i), T_N_C^GT(t_i)} -> joint solver -> v_O3
```

If the constant-twist approximation, coordinate transforms and nonlinear solver are internally consistent over `0.20 s`, O3 should recover deck velocity to a much smaller error than the runtime gate.

O3 is not a realistic sensor source. It is only a sanity upper bound.

## 7. Interpretation matrix

After O3 sanity passes:

| O1 real-image + GT camera | O2 ideal-image + PX4 camera | Interpretation |
| --- | --- | --- |
| PASS | FAIL | PX4/sample-time UAV-camera motion dominates |
| FAIL | PASS | image/Board observation dominates |
| FAIL | FAIL | both layers independently exceed the source-quality boundary |
| PASS | PASS | neither layer alone exceeds the boundary; their interaction/combination produces B0 failure |

The absolute source-quality boundary remains:

```text
horizontal velocity RMSE <= 0.10 m/s
horizontal velocity P95 <= 0.20 m/s
best lag <= 0.10 s
```

## 8. Constant-twist approximation caveat

The deck does not move at exactly constant SE(3) twist over every `0.20 s` window. O3 therefore uses a looser numerical-sanity gate (`0.02/0.04 m/s`) that is still far below the failed B0 floor. If O3 exceeds that gate, the decomposition cannot cleanly assign error to sensor layers because model approximation itself is material.

## 9. Safety meaning

No oracle is a production candidate. A diagnosis can only narrow the next research target. It cannot authorize Ground Truth usage, source switching, Landing Window promotion or dynamic descent/contact.
