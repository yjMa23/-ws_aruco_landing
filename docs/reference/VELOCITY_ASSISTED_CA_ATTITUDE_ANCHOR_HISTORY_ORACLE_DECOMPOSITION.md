# Velocity-Assisted CA Attitude Anchor/History Oracle Decomposition Theory

## 1. Causal question

The complete physical camera-attitude oracle A1 already recovers the frozen velocity-assisted CA endpoint source, while a runtime candidate built from the current production attitude plus backward-integrated PX4 body angular rate makes historical relative attitude worse. Those facts leave two physically distinct error channels entangled:

```text
absolute attitude at the current endpoint
historical relative rotation through the trailing image window
```

A full GT history changes both simultaneously. The purpose of this decomposition is to change each component independently while preserving all non-attitude inputs.

## 2. Rotation convention

Project convention:

```text
R_NC : camera optical frame -> local NED
```

For a historical frame `t_i` and current origin `t_k`, the camera-relative rotation used by the trailing image geometry is:

```text
DeltaR_i,k = R_NC(t_i)^T R_NC(t_k).
```

Changing the entire attitude history by a single left/world-side rotation leaves `DeltaR_i,k` invariant:

```text
(Q R_i)^T (Q R_k)
= R_i^T Q^T Q R_k
= R_i^T R_k.
```

That invariance enables an exact current-anchor-only oracle.

## 3. H1: historical relative-motion oracle

Let `R_k^P` be the production current camera rotation and `R_i^G`, `R_k^G` be physical GT rotations. Define:

```text
R_i^H1 = R_k^P (R_k^G)^T R_i^G.
```

At the current frame:

```text
R_k^H1 = R_k^P.
```

For any historical frame:

```text
(R_i^H1)^T R_k^H1
= (R_i^G)^T R_k^G.
```

Thus H1 has exact GT relative rotation history but retains the production absolute current anchor. Any CA recovery in H1 is attributable to historical relative attitude rather than endpoint absolute attitude.

## 4. C1: current absolute-anchor oracle

Define one constant correction at each origin:

```text
Q_k = R_k^G (R_k^P)^T.
```

Apply it to the complete production window:

```text
R_i^C1 = Q_k R_i^P.
```

Then:

```text
R_k^C1 = R_k^G
```

while:

```text
(R_i^C1)^T R_k^C1
= (R_i^P)^T R_k^P.
```

Therefore C1 corrects current absolute attitude exactly while preserving production historical relative rotation exactly. It is not equivalent to replacing every frame by GT; it contains no GT historical relative-motion correction.

## 5. A1 positive control

The previously frozen full physical attitude oracle is:

```text
R_i^A1 = R_i^G.
```

A1 corrects both endpoint absolute attitude and historical relative motion. It must reproduce the predecessor result before the H1/C1 classification is trusted.

## 6. PnP initialization isolation

Changing solver camera rotation changes the NED representation of the existing camera-relative PnP initialization unless the seed is transported with the camera frame. The project `replace_camera_pose()` helper preserves:

```text
R_NC^T (p_init_N - p_camera_N)
R_NC^T R_init_ND
```

while changing camera rotation. H1/C1/A1 must use this same transport so that branch differences are not contaminated by a different camera-relative PnP seed.

Camera position and raw corner pixels remain exactly B0 in every branch.

## 7. Why both branches may fail even when A1 passes

The image-space CA solve is nonlinear in camera orientation and deck state. If H1 alone fails and C1 alone fails but A1 passes, the result is meaningful: the useful geometry requires both a corrected current absolute camera frame and a corrected relative rotation history. This is classified as an anchor/history interaction rather than inventing a post-hoc blend.

Conversely:

- H1 alone PASS localizes the recoverable mechanism to historical relative attitude;
- C1 alone PASS localizes it to the current absolute attitude anchor;
- both PASS means either correction is independently sufficient on this design cohort.

## 8. Why this is an oracle, not a runtime candidate

Both H1 and C1 use physical Ground Truth and are intentionally impossible production sources. Their only purpose is to choose the next runtime-observable research direction. A positive branch must be followed by a separately committed runtime-source diagnosis/qualification before any held-out or production promotion.

## 9. Frozen solver semantics

The decomposition preserves the already-qualified/frozen non-attitude configuration:

```text
velocity-assisted historical camera translation
raw Planar Board corners
camera-relative PnP initialization
W = 0.15 s
constant-acceleration joint image-space endpoint solver
existing bounds/loss/tolerances
```

The endpoint source-quality gates remain unchanged. Therefore the decomposition changes exactly one logical attitude component per oracle branch.

## 10. Leakage and safety meaning

Ground Truth is loaded only after complete B0 runtime generation and baseline provenance scoring. H1/C1/A1 exist only in the offline evaluator. No GT rotation, correction matrix or classification may be surfaced to production runtime topics or configuration.

The stage cannot authorize dynamic descent/contact, Landing Window changes, future horizontal twist, `NAV_LAND` or automatic Disarm.
