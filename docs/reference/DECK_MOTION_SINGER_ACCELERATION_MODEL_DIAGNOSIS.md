# DeckMotion Singer / First-Order Gauss-Markov Acceleration Model Theory

## 1. Problem definition

The production DeckMotion translation filter uses a white-jerk constant-acceleration model:

```text
p_dot = v
v_dot = a
a_dot = w_j
```

Frozen evidence shows that the underlying K0 acceleration is materially cleaner than the quadratic-fit production override, but its current error has a stable lag-dominant component of at least roughly 0.30 s. Simple history extrapolation, velocity-assisted updates and current position-innovation correction have all failed their pre-registered gates.

This diagnosis changes exactly one structural assumption: acceleration is no longer a random walk. It is modeled as a zero-mean first-order Gauss-Markov process with correlation time `tau`.

## 2. Continuous model

For one translational axis:

```text
x = [p, v, a]^T

x_dot = A x + L w_j
```

with

```text
A = [[0, 1,       0],
     [0, 0,       1],
     [0, 0, -1/tau]]

L = [0, 0, 1]^T
E[w_j(t) w_j(t')] = q_j delta(t-t')
q_j = linear_jerk_std_mps3^2
```

The same `q_j` used by the production CA model is retained. Therefore this is a model-structure comparison, not a process-noise retune.

As `tau -> infinity`:

```text
-1/tau -> 0
```

and the continuous dynamics reduce to the production CA model.

## 3. Exact discrete transition

For `lambda = 1/tau` and one propagation interval `dt`:

```text
phi = exp(-lambda dt)
```

The exact deterministic propagation is:

```text
a+ = phi a
v+ = v + (1-phi)/lambda * a
p+ = p + dt v + (dt/lambda - (1-phi)/lambda^2) * a
```

which is equivalent to:

```text
F = exp(A dt)
```

No Euler discretization is permitted because the diagnosis is explicitly about phase behavior.

## 4. Exact discrete process covariance

The covariance increment is:

```text
Q(dt) = integral_0^dt exp(A s) L q_j L^T exp(A^T s) ds
```

The scorer computes this with the Van Loan matrix exponential. For the continuous system:

```text
M = [[ A,        L q_j L^T],
     [ 0,             -A^T]] * dt
```

and

```text
E = exp(M)
F = E_11
Q = E_12 F^T
```

followed by numerical symmetrization:

```text
Q = 0.5 * (Q + Q^T)
```

The implementation must verify finite values and nonnegative covariance diagonal within numerical tolerance.

## 5. Three-axis translation model

The N/E/D axes use the same `tau` and the same production `q_j`. The 9-state matrix is block structured over `[p_N,p_E,p_D,v_N,...,a_D]`; no cross-axis coupling is introduced.

A single shared `tau` is required for combined and rigid-body design episodes. Scenario-specific model parameters would encode simulator-profile knowledge and are forbidden.

## 6. Measurement model

The candidate receives exactly the production replay input:

```text
z_k = relative deck position at image sample time
v_uav,k = PX4 NED UAV velocity at the same aligned sample time
```

Position observation matrix:

```text
H = [I_3, 0, 0]
```

Measurement covariance is unchanged:

```text
R = diag(sigma_xy^2, sigma_xy^2, sigma_z^2)
```

The candidate is an acceleration-only architecture diagnosis; its position/velocity state is not authorized to replace production outputs.

## 7. UAV-centered coordinate compensation

The filter position state is relative deck-minus-UAV position, while velocity and acceleration states represent the deck's own NED motion. Therefore after propagating the deck state over the complete observation interval, the observation-origin displacement must be removed exactly as production does:

```text
Delta p_uav = 0.5 * (v_uav,k-1 + v_uav,k) * dt
p_rel^- <- p_rel^- - Delta p_uav
```

This compensation occurs once per full observation interval, not once per internal maximum-dt propagation substep.

## 8. Frozen measurement acceptance

Different state dynamics change innovation covariance and therefore could change an autonomous innovation gate. That would make the comparison partly a data-selection experiment.

To isolate acceleration model structure, the Singer replay follows the production update status sequence:

```text
production UPDATED      -> candidate applies the same position measurement
production REINITIALIZED-> candidate reinitializes with the same measurement/UAV velocity
production rejected     -> candidate does not consume that measurement
```

Candidate NIS is still reported as a diagnostic, but it cannot delete measurements or improve the candidate through selective rejection.

## 9. Initialization

Initialization matches production translation semantics:

```text
p0 = z0
v0 = v_uav,0
a0 = 0
```

and covariance diagonal uses the existing production initial position, velocity and acceleration variances. No warm-start from Ground Truth or from a fitted future state is allowed.

## 10. Why Singer may reduce lag

A CA random-walk acceleration prior assumes the current acceleration persists indefinitely in the mean model. With position-only measurements, the acceleration state changes only after residual information propagates through the Kalman cross-covariances, which can create phase delay.

The Singer prior adds a finite correlation time:

```text
E[a(t+Delta)|a(t)] = exp(-Delta/tau) a(t)
```

This does not create future information. It changes the causal dynamical prior so old acceleration evidence decays rather than persisting indefinitely. If the frozen lag is partly caused by excessive acceleration persistence, a finite shared `tau` can reduce current-state phase delay.

If no shared `tau` materially improves both design scenarios, the lag cannot be justified as a simple first-order acceleration-correlation mismatch and this route must close.

## 11. Safety and interpretation

A successful design result means only:

```text
Singer acceleration model deserves held-out offline replay
```

It does not mean:

- production acceleration source can be switched;
- future horizontal acceleration is trusted;
- Landing Window can use the candidate;
- dynamic descent/contact can be enabled.

Ground Truth is excluded from all candidate state generation and is used only after causal replay for error and control-overlap scoring.
