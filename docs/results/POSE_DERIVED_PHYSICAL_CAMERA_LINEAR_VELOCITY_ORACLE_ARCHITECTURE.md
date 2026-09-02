# Pose-Derived Physical Camera Linear-Velocity Oracle Architecture Freeze

## Conclusion

```text
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION
```

## Frozen design

The oracle differentiates physical **camera position**, not recorded Odometry twist. Camera position is first composed from the recorded UAV physical pose and the frozen body-to-camera extrinsic, so lever-arm motion is already represented geometrically.

For each committed visual current-image time, exactly five nearby GT camera-position samples are selected with at least two strictly before and two strictly after the query. A centered unregularized quadratic fit is solved independently per NED axis; the linear coefficient is the current-time physical camera velocity.

The estimator is fixed before scoring:

```text
support samples                    = 5
polynomial order                   = 2
minimum samples before query       = 2
minimum samples after query        = 2
maximum full support span          = 0.100 s
maximum sample distance to query   = 0.060 s
weights / regularization           = none
measurement time                   = current visual query
```

An independently constructed <=25 ms nearest-bracketing camera-position chord is used only as a local derivative sanity reference.

## Frozen gates

```text
oracle coverage                    >=99%
finite produced velocity           =100%
support span P95/max               <=0.090/0.100 s
fit position residual P95/max      <=0.005/0.015 m
quad-vs-chord RMSE/P95             <=0.10/0.20 m/s
chord common coverage              >=95%
chronological blocks               =5/5
worst-block chord RMSE              <=0.12 m/s
```

## Boundaries

This architecture is Ground-Truth offline evidence only. It does not score VehicleOdometry/VLP, access rigid held-out, modify production sources, run new SITL, or unlock descent/contact.

Exact theory/build instructions are in:

- `docs/reference/POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE.md`
- `docs/reference/POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_BUILD.md`
