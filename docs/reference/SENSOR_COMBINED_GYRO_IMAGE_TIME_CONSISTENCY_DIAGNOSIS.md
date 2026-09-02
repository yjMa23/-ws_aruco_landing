# SensorCombined Gyro PX4-Native-Time / Image-Time Consistency Theory

## 1. Why the previous result is a provenance failure

`SensorCombined.gyro_rad` is reported together with:

```text
timestamp
gyro_integral_dt
```

The message semantics define one averaged body-FRD angular-rate observation over the gyro sampling interval that ends at `timestamp`. Therefore a 4 ms measurement is naturally an interval in PX4 sample time, not a point that must first be independently warped into ROS/image time.

The failed qualification mapped every gyro endpoint into the image-time domain using a latest-prior odometry timing anchor, then subtracted the native `gyro_integral_dt` there. If the selected anchor's offset changes between adjacent gyro samples, two native-adjacent 4 ms intervals can appear separated or overlapped after mapping even though the original PX4 intervals are continuous.

This stage tests that distinction without integrating orientation.

## 2. Affine anchor model

Each accepted odometry timing record provides a causal correspondence:

```text
(tau_j, t_j)
```

where:

- `tau_j` is a PX4 sample timestamp in seconds;
- `t_j` is the corresponding project sample/image-time coordinate in seconds.

For a query in the neighborhood after that anchor, the existing mapping assumes unit rate:

```text
t = t_j + (tau - tau_j)
```

or equivalently:

```text
t = tau + b_j
b_j = t_j - tau_j.
```

If `b_j` changes between anchors, independently mapping neighboring high-rate gyro samples with different anchors creates a discontinuity equal to the offset jump:

```text
delta t_mapped
= delta tau_native + (b_{j+1} - b_j).
```

That identity is the central diagnostic.

## 3. Why image queries can be mapped in the opposite direction

The same local unit-rate anchor relation has a causal inverse:

```text
tau_q = tau_j + (t_q - t_j).
```

The anchor is chosen by project/sample time:

```text
t_j <= t_q
```

and only the latest such anchor may be used. This is causal because no timing record with mapped time later than the query participates.

Once both historical/current image queries are represented in PX4 native time, gyro interval coverage can be tested directly against native SensorCombined intervals. No gyro endpoint needs to be independently transformed into ROS time.

## 4. Native gyro interval geometry

For sample `i`:

```text
end_i   = timestamp_i
start_i = timestamp_i - gyro_integral_dt_i
```

For consecutive intervals:

```text
gap_i     = max(0, start_i - end_{i-1})
overlap_i = max(0, end_{i-1} - start_i)
```

A `2 us` numerical tolerance is used only to distinguish floating-point representation noise from a true recorded interval discontinuity. It is not an accuracy or tuning threshold.

## 5. Mapped-domain interval geometry

Under independent endpoint mapping:

```text
mapped_end_i   = timestamp_i + b(anchor_i)
mapped_start_i = mapped_end_i - gyro_integral_dt_i.
```

Hence a mapped positive gap can be decomposed into:

```text
native endpoint spacing / missing sample contribution
+
anchor offset jump contribution.
```

The diagnosis labels each mapped-gap event as `native_gap` or `anchor_jump` based on whether the corresponding native intervals already had a gap greater than 2 us.

## 6. Continuous query coverage

A P0 runtime window is structurally supported in native time only when every required interval from its oldest historical image query through its current query is covered continuously by SensorCombined native gyro intervals and no gyro calibration-count transition crosses the query interval.

This stage does not care whether integrated orientation would be accurate. It asks only whether the time-domain contract is well-defined and causal.

## 7. Why no free offset is allowed

A free timing offset would mix two different questions:

1. whether the recorded clocks/provenance already define a valid causal transform;
2. whether an empirical alignment parameter can improve physical accuracy.

The first must be solved before the second is even meaningful. Therefore this diagnosis uses only recorded timing correspondences and unit-rate local transforms.

## 8. Interpretation of outcomes

### Anchor-mapping discontinuity dominant + native query supported

This means the raw gyro intervals are sufficiently continuous, but mapping every high-rate endpoint separately into image time is the wrong representation for interval integration. A later source qualification may map image queries into PX4 native time and integrate there.

### Native stream gap dominant

This means the capture itself lacks continuous gyro interval support at the required windows. The route closes on this evidence; gap tolerance must not be expanded to hide missing measurements.

### Mixed/unresolved

This means the available provenance does not isolate a trustworthy time contract. The stage must stop rather than choose a post-hoc mapping.

## 9. Safety meaning

All calculations are offline and time-only. No Ground Truth, orientation correction, controller input, production source selection, Landing Window decision or descent/contact authority is introduced.
