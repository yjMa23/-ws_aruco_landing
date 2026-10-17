# High-Speed Constant-Velocity Relative-MPC Benchmark Plan

## 0. Document status

This document freezes the **design and control-envelope qualification contract** for a future
high-speed constant-velocity moving-deck benchmark.

It does **not** authorize any of the following:

- adding or running `constant2`, `constant4`, or `constant6` SITL scenarios;
- changing the historical `constant02 = 0.2 m/s` or `constant = 0.4 m/s` semantics;
- changing the production/default controller parameter file;
- dynamic roll/pitch/combined descent or contact;
- weakening Landing Window, visual-integrity, touchdown, or Ground-Truth isolation gates;
- feeding simulator Ground Truth into estimation or control.

The next implementation stage is allowed to add isolated scenario/profile plumbing and
unit/dry-run tests only. Formal SITL remains gated by the qualification rules below.

Audit baseline:

- project repository: `/home/j/ws_aruco_landing`;
- project baseline commit at audit start: `43231d4 plan: add strong traditional MPC benchmark roadmap`;
- external PX4 repository inspected read-only: `/home/j/PX4-Autopilot`;
- inspected PX4 commit: `2ba5840a19`;
- SITL model selected by the project launcher: `gz_x500_mono_cam_down`;
- PX4 autostart persisted in the current SITL rootfs: `SYS_AUTOSTART=4014`.

The audit intentionally does not modify the external PX4 checkout.

---

## 1. Benchmark question

The candidate deck profiles are:

| Candidate | Horizontal deck velocity | Heave | Roll/Pitch | Status |
| --- | ---: | ---: | ---: | --- |
| `constant2` | 2.0 m/s | 0 | 0 | candidate only |
| `constant4` | 4.0 m/s | 0 | 0 | candidate only |
| `constant6` | 6.0 m/s | 0 | 0 | candidate only |

All three are horizontal constant-velocity translations. They are intended to answer a
narrow question:

> Can the existing PX4 + Offboard + moving-target outer loop + Relative MPC architecture
> fairly track a predictable constant-velocity deck at progressively higher speed, before
> motion unpredictability, heave, deck attitude, or contact dynamics are introduced?

A failed episode may be called an MPC tracking failure only after the complete capture and
control envelope has first been qualified. A speed outside that envelope is
`CONTROL_ENVELOPE_NOT_QUALIFIED`, not `TRACKING_FAILURE`.

---

## 2. Frozen control model

The benchmark keeps the existing Relative MPC state and control semantics:

```text
e     = p_deck - p_uav
v_rel = v_deck - v_uav
x     = [e_x, e_y, v_rel_x, v_rel_y]
u     = UAV horizontal acceleration
```

Continuous horizontal dynamics are:

```math
\dot e = v_{rel}
```

```math
\dot v_{rel} = a_{deck} - a_{uav}
```

For the constant-velocity candidates:

```math
a_{deck} \approx 0
```

No absolute-state MPC redesign is authorized. The benchmark must keep the current PX4
low-level position/velocity controller and use Relative MPC only as the existing horizontal
relative-feedback layer.

The current MPC discretization remains the baseline:

```text
sample_period_s = 0.05 s
horizon_steps   = 20
horizon         = 1.00 s
```

Horizon tuning is deferred until the high-speed envelope itself is qualified.

---

## 3. Stage 1 audit: current outer-loop envelope

### 3.1 Project-side limits verified from the production YAML/code

The following values were re-read from
`src/aruco_precision_landing_cpp/config/px4_aruco_landing.yaml` and the associated guidance
and controller implementations:

| Contract | Current value | Meaning | High-speed consequence |
| --- | ---: | --- | --- |
| `max_rendezvous_speed_mps` | 2.0 m/s | maximum GNSS position-reference slew | zero reference-speed margin already at 2 m/s |
| GNSS `max_target_step_m` | 0.20 m | per-cycle GNSS position-reference step | at 20 Hz implies an independent 4.0 m/s slew ceiling |
| `tracking.max_position_target_speed_mps` | 2.0 m/s | visual tracking position-reference slew | saturates at 2 m/s |
| `tracking.max_position_target_step_m` | 0.20 m | per-cycle tracking position-reference step | at 20 Hz implies an independent 4.0 m/s slew ceiling |
| `tracking.max_velocity_feedforward_mps` | 1.5 m/s | horizontal velocity-FF norm limit | full 2/4/6 m/s deck FF cannot pass |
| `tracking.max_velocity_feedforward_acceleration_mps2` | 1.0 m/s² | velocity-FF slew rate | 2/4/6 m/s FF build-up requires at least 2/4/6 s from zero |
| `relative_mpc.maximum_uav_speed_mps` | 2.0 m/s | soft absolute-UAV-speed envelope in the QP | 2 m/s is boundary, 4 m/s consumes all default slack, 6 m/s exceeds it |
| `relative_mpc.maximum_acceleration_mps2` | 1.5 m/s² | MPC horizontal acceleration input bound | feedback authority cap after visual handover |
| `relative_mpc.maximum_acceleration_increment_mps2` | 0.25 m/s²/cycle | MPC input increment bound | equivalent command-increment scale is 5 m/s³ at 20 Hz |
| `relative_mpc.maximum_speed_slack_mps` | 2.0 m/s | maximum soft speed violation | must not be used to hide an unqualified UAV speed |
| `relative_mpc.sample_period_s` | 0.05 s | MPC sample period | 20 Hz |
| `relative_mpc.horizon_steps` | 20 | prediction steps | 1.00 s horizon |

For both GNSS and visual position targets, the implementation uses:

```math
\Delta p_{max}
=
\min(v_{target,max}\,\Delta t,\;\Delta p_{step,max})
```

Therefore the effective position-reference slew is:

```math
v_{ref,effective}
=
\min\left(
v_{target,max},
\frac{\Delta p_{step,max}}{\Delta t}
\right)
```

With `0.20 m` and `0.05 s`, the step gate alone is `4.0 m/s`. Raising only the
speed parameter to 7-8 m/s would therefore still leave a hidden 4 m/s reference bottleneck.

For a 7 m/s candidate reference envelope at 20 Hz, the corresponding minimum step is
`0.35 m`; for 8 m/s it is `0.40 m`.

### 3.2 Landing Window must remain unchanged

The current reactive Landing Window is:

```text
enter horizontal error       = 0.15 m
exit horizontal error        = 0.25 m
enter horizontal rel. speed  = 0.15 m/s
exit horizontal rel. speed   = 0.25 m/s
enter deck tilt              = 5 deg
exit deck tilt               = 8 deg
required continuous duration = 1.00 s
```

These are acceptance/safety gates, not tuning knobs for obtaining a high-speed success.
They remain frozen during the high-speed benchmark.

---

## 4. Capture-chain audit: the first hard bottleneck

### 4.1 State sequence and initial geometry

The relevant state sequence is:

```text
ARM_AND_TAKEOFF
-> WAIT_DECK_GNSS
-> RENDEZVOUS_GNSS
-> ACQUIRE_ARUCO
-> VISUAL_HANDOVER
-> TRACK_TARGET
-> WAIT_LANDING_WINDOW
```

The moving deck starts at approximately world `[0, 0, 2]` for the existing constant
profiles.

The launcher currently spawns the UAV at:

```text
legacy environment : x = -4 m
marine environment : x = -12 m
```

Thus the horizontal deck lead is already at least 4 m or 12 m before takeoff/rendezvous
transients are counted. A faster deck increases this lead while the UAV climbs.

### 4.2 GNSS rendezvous is position-only today

In `RENDEZVOUS_GNSS` and `ACQUIRE_ARUCO`, the controller:

1. reads deck GNSS position and velocity;
2. moves the horizontal **position target** toward the GNSS deck position;
3. does **not** publish deck horizontal velocity feedforward;
4. enters `ACQUIRE_ARUCO` only when actual UAV-to-deck horizontal distance is
   `<= rendezvous_radius_m = 2.0 m`.

At the beginning of every control cycle, horizontal velocity/acceleration feedforward is
cleared. The GNSS states do not re-enable it. Velocity feedforward is first produced by the
visual moving-target tracking controller later.

This is more restrictive than a simple reference-speed cap.

For an idealized PX4 position loop with the audited horizontal position gain

```text
MPC_XY_P = 0.95 (m/s)/m
```

and a moving position target with no velocity feedforward:

```math
v_{uav} \approx K_p e
```

so the constant-speed steady tracking lag is approximately:

```math
e_{ss} \approx \frac{V_{deck}}{K_p}
```

| Deck speed | Approx. pure-position steady lag | Current 2 m rendezvous radius |
| ---: | ---: | --- |
| 2 m/s | 2.11 m | outside/borderline |
| 4 m/s | 4.21 m | outside |
| 6 m/s | 6.32 m | outside |

This idealized calculation ignores inner-loop dynamics and therefore is not a measured
SITL result, but it is sufficient to identify the architecture-level problem: **raising
`max_rendezvous_speed_mps` alone cannot produce a fair 2/4/6 m/s capture benchmark.**

The high-speed path needs a default-off, benchmark-specific GNSS capture velocity
feedforward (or an equivalently justified moving-reference compensation) based only on the
already available deck GNSS velocity. Ground Truth is forbidden.

The preferred minimal architecture is:

```text
RENDEZVOUS_GNSS / ACQUIRE_ARUCO:
position reference = rate-limited deck GNSS position
velocity FF         = rate-limited deck GNSS horizontal velocity

VISUAL_HANDOVER:
blend position source as today
keep velocity reference continuous and bounded

TRACK_TARGET:
switch to the existing visual estimator + Relative MPC path
```

The default production path must remain unchanged unless an explicit isolated high-speed
profile enables this capture feedforward.

### 4.3 Visual acquisition/handover is not a substitute for speed matching

Verified timing/consistency contracts include:

```text
aruco_acquire_duration_s              = 0.5 s
visual_handover_duration_s            = 0.5 s
handover_max_horizontal_difference_m  = 3.0 m
max_visual_measurement_jump_m         = 0.5 m
visual_loss_short_timeout_s           = 0.5 s
visual_loss_long_timeout_s            = 2.0 s
```

The `3.0 m` handover gate checks GNSS-vs-visual deck position consistency; it is not a
UAV-to-deck relative-speed gate and must not be misinterpreted as capture headroom.

The close-range camera model has approximately:

```text
horizontal_fov = 1.74 rad
resolution     = 1280 x 960
near clip      = 0.02 m
```

At about 3 m camera-to-deck height, the ideal horizontal half-footprint is on the order of
`3*tan(1.74/2) ~= 3.56 m`. A 6 m/s unmatched relative motion moves about 3 m during only
0.5 s. Therefore stable visual acquisition cannot be treated as a mechanism for recovering
a large pre-existing speed mismatch. The UAV must establish approximate deck-speed
matching before or during GNSS capture.

---

## 5. Relative-MPC speed-envelope audit

The QP state stores `v_rel = v_deck - v_uav`, but the implemented speed constraint is a
soft bound on **absolute UAV horizontal velocity**. At steady constant-speed tracking
`v_rel ~= 0`, the required UAV speed is approximately the deck speed.

With the current:

```text
maximum_uav_speed_mps  = 2.0
maximum_speed_slack_mps = 2.0
```

the required steady slack is approximately:

```math
s_{required} = \max(0, V_{deck} - 2.0)
```

| Deck speed | Required steady UAV speed | Default speed slack needed | Interpretation |
| ---: | ---: | ---: | --- |
| 2 m/s | >=2 m/s | 0 m/s | exactly on nominal MPC speed boundary; no robust headroom |
| 4 m/s | >=4 m/s | 2 m/s | consumes the complete allowed slack; not a qualified operating point |
| 6 m/s | >=6 m/s | 4 m/s | exceeds maximum slack; near-zero relative speed is outside current QP envelope |

The high-speed benchmark must raise the **qualified nominal UAV speed envelope**, not
increase speed slack to conceal operation outside the nominal envelope. The speed slack is
a numerical robustness mechanism, not an experimental-performance knob.

---

## 6. PX4 inner-loop audit

### 6.1 Actual SITL airframe provenance

The project launches:

```text
PX4_SIM_MODEL = gz_x500_mono_cam_down
SYS_AUTOSTART = 4014
```

PX4 airframe `4014_gz_x500_mono_cam_down` sources `4001_gz_x500`. The x500 airframe
does not override the horizontal position-control speed/tilt/gain defaults apart from its
own vehicle-specific settings such as hover thrust.

Relevant audited PX4 parameter values are:

| PX4 contract | Effective/source value at audit | Role |
| --- | ---: | --- |
| `MPC_XY_VEL_MAX` | 12.0 m/s | absolute horizontal velocity-controller ceiling |
| `MPC_TILTMAX_AIR` | 45 deg | in-air tilt ceiling |
| `MPC_THR_HOVER` | 0.60 | x500 airframe override |
| `MPC_THR_MAX` | 1.0 | maximum collective thrust |
| `MPC_XY_P` | 0.95 | position-error to velocity correction |
| `MPC_XY_VEL_P_ACC` | **1.4 in current persisted SITL rootfs** | velocity-error proportional acceleration gain |
| `MPC_XY_VEL_I_ACC` | 0.4 source default | velocity integral gain |
| `MPC_XY_VEL_D_ACC` | 0.2 source default | velocity derivative gain |
| `MPC_ACC_HOR` | 3.0 m/s² source default | PX4 autonomous/manual trajectory-generator acceleration setting |
| `MPC_ACC_HOR_MAX` | 5.0 m/s² source default | position/manual-mode limit; not the direct Offboard acceleration-FF clamp |
| `MPC_JERK_MAX` | 8.0 m/s³ source default | position/manual smoothing; not a direct Offboard acceleration-FF clamp |
| `MPC_JERK_AUTO` | 4.0 m/s³ source default | autonomous trajectory-generation jerk |

The current `parameters.bson` contains `MPC_XY_VEL_P_ACC ~= 1.4`, while PX4 source
default is 1.8. The present launcher labels its CLI override "temporary", but PX4 rootfs
persistence means a prior override can survive into a later run.

Therefore every future high-speed run must save and verify an explicit relevant PX4
parameter snapshot. It must not silently inherit whatever happens to be in
`build/px4_sitl_default/rootfs/parameters.bson`.

For the first high-speed qualification, the low-level gain should be **frozen**, not tuned
per deck speed. A gain change is a separate ablation, not a way to rescue a failed speed.

### 6.2 TrajectorySetpoint position/velocity/acceleration semantics

PX4 `PositionControl` processes simultaneous finite setpoints as a cascade:

1. position error creates a velocity correction;
2. finite velocity setpoint is added as velocity feedforward;
3. the combined horizontal velocity is limited by `MPC_XY_VEL_MAX`;
4. velocity PID creates an acceleration correction;
5. finite acceleration setpoint is added as acceleration feedforward;
6. the resulting acceleration is converted to attitude/thrust and bounded by tilt/thrust.

Therefore the project is allowed to publish position + velocity FF + Relative-MPC
acceleration FF simultaneously; this is the existing control contract.

Important qualification detail:

- `MPC_ACC_HOR`, `MPC_ACC_HOR_MAX`, and `MPC_JERK_MAX` are **not** direct hard clamps
  on a finite external Offboard acceleration feedforward in this position-control path.
- The practical direct limits for the resulting command are the velocity ceiling,
  attitude/tilt limit, thrust availability, estimator/controller bandwidth, and the
  vehicle's actual dynamics.
- Consequently, the PX4 source value `MPC_ACC_HOR=3 m/s²` must not be cited as proof that
  an x500 has been experimentally qualified for 3 m/s² Offboard tracking.

A 3 m/s² horizontal acceleration requires the ideal tilt:

```math
\theta \approx \tan^{-1}\left(\frac{3}{g}\right) \approx 17.0^\circ
```

which is well below the current 45 deg PX4 air tilt limit. This makes 3 m/s² a reasonable
**candidate outer-loop qualification value**, not an already verified vehicle capability.

### 6.3 What the PX4 audit does and does not prove

The audit proves that the PX4 software configuration does not impose a 2, 4, or 6 m/s hard
horizontal speed ceiling: its current controller ceiling is 12 m/s.

It does **not** prove that the x500 can sustain 7-8 m/s with acceptable tracking,
acceleration, tilt, thrust margin, or estimator quality. The quantity used for benchmark
fairness must therefore be:

```text
qualified_uav_speed_envelope
```

measured by a dedicated safe-altitude control-envelope qualification, not simply
`MPC_XY_VEL_MAX`.

---

## 7. Stage 2: finite-acceleration capability analysis

### 7.1 Minimum sustained speed and closing-speed margin

For a constant deck:

```math
V_{uav,sustain} \ge V_{deck}
```

is only the condition for zero relative speed. Capture additionally needs positive closing
speed:

```math
V_{close} = V_{uav,qualified} - V_{deck} > 0
```

This plan pre-registers a conservative capture-margin target:

```text
V_close,qualified >= 1.0 m/s
```

for a candidate speed to enter full-chain smoke testing. This is a benchmark-design gate,
not a production safety threshold.

Thus a 6 m/s deck requires a separately demonstrated UAV envelope of at least about
7 m/s before it can be called a fair full-chain candidate.

### 7.2 Time to the Landing Window relative-speed gate

Let the UAV begin the horizontal acceleration segment with approximately zero horizontal
speed. To reach the Landing Window entry condition:

```math
|v_{rel}| \le v_g = 0.15\;m/s
```

the UAV must reach approximately:

```math
v_{uav} \ge V_{deck} - v_g
```

Under a finite constant acceleration upper bound `a_q`, the optimistic minimum time is:

```math
t_{gate}
\approx
\frac{V_{deck}-v_g}{a_q}
```

and the deck-to-UAV relative distance accumulated during that acceleration is:

```math
\Delta x_{rel,acc}
=
V_{deck}t_{gate}
-
\frac12 a_q t_{gate}^2
=
\frac{V_{deck}^2-v_g^2}{2a_q}
```

This explicitly forbids the invalid assumption that the UAV jumps instantaneously from
0 to 6 m/s.

Two values are shown below:

- `a_q=1.5 m/s²`: current Relative-MPC acceleration cap, useful as a conservative
  controller-side reference;
- `a_q=3.0 m/s²`: candidate high-speed qualification acceleration, **not yet verified**.

| Deck speed | Assumed finite accel | Min time to 0.15 m/s rel-speed gate | Extra relative lag during acceleration |
| ---: | ---: | ---: | ---: |
| 2 m/s | 1.5 m/s² | 1.23 s | 1.33 m |
| 2 m/s | 3.0 m/s² | 0.62 s | 0.66 m |
| 4 m/s | 1.5 m/s² | 2.57 s | 5.33 m |
| 4 m/s | 3.0 m/s² | 1.28 s | 2.66 m |
| 6 m/s | 1.5 m/s² | 3.90 s | 11.99 m |
| 6 m/s | 3.0 m/s² | 1.95 s | 6.00 m |

Adding only the initial spawn separation, before takeoff delay and other dynamics:

| Deck speed | `a_q=3 m/s²`: lower-bound legacy separation at gate | `a_q=3 m/s²`: lower-bound marine separation at gate |
| ---: | ---: | ---: |
| 2 m/s | >=4.66 m | >=12.66 m |
| 4 m/s | >=6.66 m | >=14.66 m |
| 6 m/s | >=10.00 m | >=18.00 m |

These are optimistic lower bounds. Real capture can require more distance because:

- takeoff occurs before horizontal rendezvous is complete;
- acceleration cannot perfectly follow an ideal constant command;
- the current GNSS phase has no velocity feedforward;
- position/velocity/tilt/thrust limits and estimator delay act together;
- visual acquisition requires the deck to enter and remain in the camera footprint.

### 7.3 Velocity-FF build-up

With the current velocity-FF acceleration slew of 1 m/s², a zero-to-deck-speed FF step
requires at least:

| Deck speed | Current 1 m/s² FF slew | Candidate 2.5 m/s² FF slew |
| ---: | ---: | ---: |
| 2 m/s | 2.0 s | 0.8 s |
| 4 m/s | 4.0 s | 1.6 s |
| 6 m/s | 6.0 s | 2.4 s |

The current 1.5 m/s FF magnitude limit also saturates below every candidate speed. A
high-speed profile therefore needs both a higher FF ceiling and a higher, independently
qualified FF slew.

### 7.4 MPC acceleration-increment sensitivity

At 20 Hz:

```math
j_{command-scale}
\approx
\frac{\Delta a_{max}}{0.05}
```

so:

```text
0.25 m/s²/cycle -> 5 m/s³ command-increment scale
0.40 m/s²/cycle -> 8 m/s³ command-increment scale
0.50 m/s²/cycle -> 10 m/s³ command-increment scale
```

This is an MPC command-slew interpretation, not proof of actual airframe jerk.

Importantly, Relative MPC is not the current controller in `RENDEZVOUS_GNSS`. Increasing
`relative_mpc.maximum_acceleration_increment_mps2` cannot repair the pre-visual capture
architecture. It should therefore remain at 0.25 in the first minimum-change
qualification unless post-handover evidence specifically shows that it is the bottleneck.

---

## 8. Stage 3: isolated high-speed profile design

### 8.1 Production defaults remain immutable

Do not edit the historical semantics in:

`src/aruco_precision_landing_cpp/config/px4_aruco_landing.yaml`

The future implementation must use an explicit isolated high-speed profile or launch-time
parameter overlay whose complete effective configuration is saved into each episode.

The same high-speed profile must be used for 2/4/6 m/s. Do not tune parameters separately
after seeing a speed's result.

### 8.2 Candidate high-speed envelope

The first implementation should support a single pre-registered candidate envelope around:

| Parameter/contract | Candidate | Rationale |
| --- | ---: | --- |
| GNSS reference speed | 7.0 m/s | leaves 1 m/s nominal closing margin for 6 m/s |
| GNSS position step | >=0.35 m/cycle | avoids hidden 4 m/s step ceiling at 20 Hz |
| GNSS velocity FF gain | 1.0 | removes pure-position steady moving-target lag |
| GNSS velocity FF ceiling | 6.5-7.0 m/s | allows full deck-speed feedforward |
| GNSS velocity FF slew | about 2.5 m/s² | finite, fixed across all candidate speeds |
| tracking position-reference speed | 7.0 m/s | same fixed high-speed reference envelope |
| tracking position step | >=0.35 m/cycle | consistent with 7 m/s at 20 Hz |
| tracking velocity-FF gain | 1.0 | constant-velocity kinematic feedforward |
| tracking velocity-FF ceiling | 6.5-7.0 m/s | avoids clipping the 6 m/s deck FF |
| tracking velocity-FF acceleration slew | about 2.5 m/s² | fixed finite build-up |
| Relative-MPC UAV speed envelope | 7.0 m/s | nominally covers 6 m/s + 1 m/s headroom |
| Relative-MPC acceleration | **start with 1.5 m/s²; qualify 3.0 only if needed** | avoid changing feedback authority before evidence |
| Relative-MPC delta-acceleration | **start with 0.25/cycle** | capture bottleneck is pre-MPC; avoid unnecessary retune |
| Relative-MPC sample period | 0.05 s | frozen |
| Relative-MPC horizon | 20 steps / 1.00 s | frozen until later horizon ablation |
| PX4 `MPC_XY_VEL_MAX` | keep 12 m/s | already above candidate; do not raise |
| PX4 `MPC_TILTMAX_AIR` | keep 45 deg | do not raise |
| PX4 velocity-loop gains | freeze one explicit snapshot | no per-speed tuning |

The user-proposed 3 m/s² and 0.4-0.5 m/s²/cycle values remain legitimate *secondary
candidates*, but they are not the first minimum-change profile because they do not solve the
actual pre-handover bottleneck. They may only be promoted after saturation evidence from
safe-altitude qualification.

### 8.3 Parameter classification

#### Physical/PX4/controller envelope

These represent the low-level flight-control or vehicle envelope and must not be casually
raised:

- `MPC_XY_VEL_MAX`;
- `MPC_TILTMAX_AIR`;
- thrust limits;
- low-level position/velocity gains;
- actual achievable acceleration, tilt, and sustained speed of the x500 model.

#### Outer-loop artificial limits

These may be increased **only in the isolated high-speed profile**, because the current
values were chosen for the historical low-speed landing task:

- `max_rendezvous_speed_mps`;
- GNSS `max_target_step_m`;
- `tracking.max_position_target_speed_mps`;
- `tracking.max_position_target_step_m`;
- `tracking.max_velocity_feedforward_mps`;
- `tracking.max_velocity_feedforward_acceleration_mps2`;
- `relative_mpc.maximum_uav_speed_mps`;
- if evidence requires it, `relative_mpc.maximum_acceleration_mps2`;
- if evidence requires it, `relative_mpc.maximum_acceleration_increment_mps2`.

#### Safety/integrity gates that must not be relaxed for a better result

Do not widen these simply because a high-speed episode fails:

- Landing Window 0.15 m / 0.15 m/s entry thresholds;
- Landing Window 1.00 s dwell;
- Landing Window tilt limits;
- visual freshness and visual-loss timeouts;
- visual measurement jump integrity check;
- GNSS-vs-visual consistency check;
- rendezvous acceptance radius as a shortcut for poor capture;
- Relative-MPC speed slack as a substitute for a qualified nominal UAV speed;
- solver time limit / nonfinite checks / fallback safety;
- final-descent/contact authorization;
- Ground Truth isolation.

If one of these gates blocks a candidate, classify the cause; do not tune away the gate.

---

## 9. Fairness and qualification rules

### 9.1 A speed is an effective MPC benchmark only if

All of the following must hold before its episodes may contribute to an algorithm-quality
claim:

1. `V_deck < V_uav,qualified`.
2. Pre-registered capture closing margin is at least 1.0 m/s.
3. GNSS/reference and visual-tracking position-slew ceilings exceed deck speed with
   non-zero margin.
4. Velocity FF can represent the deck speed without steady clipping.
5. Relative-MPC nominal UAV speed envelope covers deck speed without relying on material
   speed slack.
6. Safe-altitude vehicle qualification demonstrates acceptable velocity, acceleration,
   tilt, and thrust activity.
7. GNSS rendezvous, ArUco acquisition, and visual handover complete using runtime
   measurements only.
8. Ground Truth leakage into control is exactly zero.
9. No nonfinite command, unsafe fallback, or unclassified infrastructure issue occurs.
10. Landing Window thresholds remain the same as the historical contract.

If any prerequisite envelope is not independently qualified, the speed is:

`CONTROL_ENVELOPE_NOT_QUALIFIED`

and the episode must not be used as evidence that Relative MPC itself failed.

### 9.2 Capture capability versus tracking capability

After the envelope is qualified:

- failure before successful visual handover due to inability to close on or retain the deck
  is `CAPTURE_CAPABILITY_FAILURE`;
- failure after successful handover with healthy estimation/safety/solver and a qualified
  control envelope may be `TRACKING_FAILURE`.

This separation is mandatory in paper tables.

---

## 10. Current 2/4/6 qualification verdict

These are **design-stage verdicts**, not SITL results.

### 10.1 2 m/s

Current production/default configuration:

`CONTROL_ENVELOPE_NOT_QUALIFIED`

Reasons:

- GNSS reference speed is exactly 2 m/s, leaving zero reference closing margin;
- pure-position GNSS capture predicts about 2.11 m steady lag versus a 2.0 m rendezvous
  radius;
- tracking velocity FF clips at 1.5 m/s;
- Relative-MPC nominal UAV speed is exactly 2 m/s, leaving zero robust speed headroom.

With the isolated high-speed profile **plus benchmark-specific GNSS velocity FF**, 2 m/s is
the first and most likely fair qualification candidate.

### 10.2 4 m/s

Current production/default configuration:

`CONTROL_ENVELOPE_NOT_QUALIFIED`

Reasons:

- GNSS and tracking speed references are currently 2 m/s;
- even if those speed values alone were raised, the 0.20 m/cycle step creates a 4 m/s
  ceiling with zero closing margin;
- pure-position GNSS capture predicts about 4.21 m steady lag;
- the current MPC requires the full 2 m/s soft speed slack to represent 4 m/s steady UAV
  speed.

The PX4 software envelope itself does not rule out 4 m/s. With a 7 m/s isolated reference
envelope, GNSS velocity FF, >=0.35 m step, full velocity feedforward, and a qualified x500
safe-altitude envelope, 4 m/s is a reasonable formal-paper target.

### 10.3 6 m/s

Current production/default configuration:

`CONTROL_ENVELOPE_NOT_QUALIFIED`

Reasons:

- the same capture/reference limits above are violated more severely;
- pure-position GNSS capture predicts about 6.32 m steady lag;
- current Relative-MPC steady 6 m/s operation would require about 4 m/s speed slack while
  only 2 m/s is allowed;
- finite-acceleration catch-up distance is materially larger;
- a 7 m/s qualified UAV envelope leaves only about 1 m/s nominal closing margin.

PX4's 12 m/s software velocity ceiling and 45 deg tilt ceiling do not by themselves reject
6 m/s, so 6 m/s remains a legitimate **control-envelope boundary candidate**. It is not
yet suitable as the default formal-paper maximum until a separate 7 m/s-class sustained
speed/capture qualification passes.

### 10.4 Recommended formal maximum at this stage

Recommended paper plan:

```text
formal target after qualification: up to 4 m/s
6 m/s: retain as boundary/exploratory qualification candidate
```

This recommendation is intentionally conservative. It may be raised to 6 m/s only if the
same fixed high-speed profile independently demonstrates:

- >=7 m/s qualified safe-altitude UAV speed envelope;
- >=1 m/s capture closing margin;
- successful GNSS capture and visual handover without widening safety gates;
- low velocity/acceleration/tilt saturation;
- stable solver and finite outputs across the pre-registered smoke seeds.

It must not be raised merely because a single 6 m/s episode happens to complete.

---

## 11. Stage 4 pre-registered safe-altitude smoke matrix

No touchdown is authorized in the first high-speed matrix.

Freeze:

```text
experiment profile = safe-altitude
tracking mode       = RELATIVE_MPC
deck heave          = 0
deck roll/pitch     = 0
Ground Truth input  = forbidden
seeds               = [1, 2, 3]
```

Matrix:

| Scenario | Seeds | Minimum episodes | Contact/descent |
| --- | --- | ---: | --- |
| `constant2` | 1,2,3 | 3 | forbidden |
| `constant4` | 1,2,3 | 3 | forbidden |
| `constant6` | 1,2,3 | 3 | forbidden |

Before this matrix is allowed to start, the isolated scenario/profile implementation must
pass unit and dry-run tests, and the x500 high-speed control envelope must be explicitly
snapshotted/qualified.

Every episode must record at least:

- episode completion/success;
- GNSS rendezvous success;
- visual acquisition success;
- visual handover time;
- state-transition timeline;
- horizontal tracking RMSE/P95;
- relative-horizontal-speed RMSE/P95;
- maximum relative speed;
- position-reference saturation ratio;
- velocity-FF saturation ratio;
- acceleration-command saturation ratio;
- PX4 horizontal velocity-limit activity if observable;
- tilt maximum and tilt-limit activity;
- thrust-limit activity if observable;
- Relative-MPC solve mean/P95/max;
- solver status/failure count;
- fallback count;
- deadline miss;
- Landing Window open fraction;
- Landing Window reject reasons;
- Ground Truth leakage;
- nonfinite output count;
- effective controller and PX4 parameter snapshot.

The evaluator must distinguish at least:

```text
CAPTURE_CAPABILITY_FAILURE
CONTROL_ENVELOPE_NOT_QUALIFIED
TRACKING_FAILURE
ESTIMATION_FAILURE
SAFETY_GATE_FAILURE
SOLVER_FAILURE
INFRASTRUCTURE_FAILURE
```

`NOT_APPLICABLE` remains a separate applicability result and must never be converted into
a touchdown failure.

---

## 12. Stage 5 horizon ablation -- design only

Horizon ablation is forbidden until the high-speed constant-velocity envelope has passed
qualification.

Then compare, with the same scenario/seed/profile/weights/safety gates:

| Horizon | dt | Steps |
| ---: | ---: | ---: |
| 0.30 s | 0.05 s | 6 |
| 0.50 s | 0.05 s | 10 |
| 1.00 s | 0.05 s | 20 |

Keep fixed:

- state/control weights;
- speed/acceleration envelopes;
- feedforward gains and limits;
- Landing Window thresholds;
- PX4 parameter snapshot;
- scenario seed;
- estimator configuration.

Evaluate:

- horizontal RMSE/P95;
- relative-speed RMSE/P95;
- velocity/acceleration saturation;
- solve mean/P95/max;
- solver fallback;
- deadline miss.

Do not choose a horizon per speed or per seed after seeing outcomes.

---

## 13. Next implementation stage

The next concrete stage is:

> **Implement isolated constant2/4/6 scenarios + high-speed parameter profile + unit/dry-run tests**

Required implementation order:

1. Add isolated `constant2`, `constant4`, `constant6` scenario files without modifying
   `constant02` or `constant`.
2. Add a single explicit high-speed controller/profile path; production/default YAML remains
   unchanged.
3. Add a default-off GNSS capture horizontal velocity-feedforward path using the existing
   runtime deck GNSS velocity, including bounded magnitude and finite slew.
4. Make GNSS and visual position-step limits consistent with the selected high-speed
   reference envelope; do not raise speed without raising the hidden per-cycle step
   coherently.
5. Add explicit profile fields for tracking velocity-FF ceiling/slew and Relative-MPC
   nominal UAV speed envelope.
6. Keep Relative-MPC acceleration at 1.5 m/s² and delta-acceleration at 0.25/cycle in the
   first minimum-change profile; expose 3.0 and 0.4-0.5 only as later qualification
   candidates, not automatic defaults.
7. Extend launcher/dry-run validation to reject a profile if:
   - target-step / dt is below the requested speed envelope;
   - requested deck speed is >= nominal UAV/reference envelope;
   - capture closing margin is <1.0 m/s;
   - velocity-FF ceiling is below deck speed;
   - a forbidden descent/contact mode is enabled.
8. Snapshot and verify the relevant PX4 parameters before any future SITL run; do not
   silently inherit rootfs parameter persistence.
9. Add unit tests for profile parsing, target-step consistency, capture-FF limiting/slew,
   failure classification, and no-default-regression.
10. Run only unit/dry-run tests in that implementation stage. Do not run the 2/4/6 SITL
    smoke matrix until the implementation checkpoint is committed and reviewed.

Acceptance for the next implementation stage:

```text
historical constant02/constant semantics unchanged
production/default controller YAML unchanged
constant2/4/6 isolated and discoverable
high-speed profile is explicit and default-off
GNSS capture FF uses runtime GNSS only
Ground Truth control paths remain impossible
safe-altitude only
dry-run rejects zero/negative closing margin
dry-run rejects hidden target-step bottlenecks
unit tests PASS
git diff --check PASS
only task-related files committed
```
