# Coherent Runtime Camera Relative-Motion Source Build

Implement only offline `scripts/evaluate_coherent_runtime_camera_relative_motion_source.py`, one deterministic regression, and CTest registration. Reuse committed tracked KLT/PnP/twist/scoring, B0/C0 oracle utilities, VehicleOdometry timing mapping, NED velocity integration, and body-FRD SO(3) integration. Production code/config remains untouched.

Use one unified VehicleOdometry-derived record containing sample timestamp, mapped sample time, effective Bag release order, NED velocity, body-FRD angular rate, reset counter and quality. Require NED pose/velocity frames, finite data, and `history_inserted=true` timing provenance. For image pair `[t0,t1]`, admit only records released by the current image and with sample time `<=t1`; require one reset epoch and max support gap `<=0.024 s`. No sample after `t1` may close the endpoint.

Use current B0 body pose as the only endpoint anchor. Reconstruct `p_prev=p_cur-integral(v_NED dt)` and `R_prev` by backward right-multiplicative midpoint integration of body angular rate. Compose both camera endpoints with frozen `T_BC`; this naturally includes rotation/lever-arm translation coupling. Current camera pose must match B0 within `1e-12 m / 1e-12 rad`.

Design reads only `results/runtime_attitude_source_capture_20260902/combined_s1`: reproduce B0, generate/freeze runtime candidates without GT, check causality, then load C0/GT for scoring. Define `e_cam=||(v_coherent-v_C0)_NE||` and B0 reference identically. Require coverage>=99%, future receipt/sample usage=0, camera-motion RMSE/P95<=0.08/0.14 m/s, ratio<=0.70, plus existing deck-velocity RMSE/P95<=0.10/0.20 m/s, |lag|<=0.05 s, pixel P95<=2 px, 5/5 blocks and worst-block<=0.12 m/s. Design failure forbids held-out access.

Regression must cover identity, translation, rotation, combined lever-arm motion, reset/gap/future fail-closed, endpoint invariance, synthetic SE(3), and held-out isolation. Run predecessor tests and full colcon before commit. No new SITL, production source switch, Landing Window change, descent/contact, NAV_LAND, or Disarm.
