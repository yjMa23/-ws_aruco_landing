# DeckMotionEstimator KF Acceleration Causal Forecast Diagnosis Build & Validation

## 1. 实现边界

优先只新增 offline Python scorer/test，复用当前已经验证的 replay-only：

```text
ACCEL_SOURCE <index>
```

以及其中的：

```text
sample_time
fit_valid
underlying K0 acceleration
fitted acceleration
production-selected acceleration
```

若这些字段足以完成 history construction，则禁止继续修改 C++ estimator/replay。不得新增 runtime ROS topic、YAML 或 node parameter。

## 2. Planned scorer

```text
scripts/diagnose_deck_motion_kf_acceleration_causal_forecast.py
```

输入必须是两个 episode directory，而不是任意 Bag 列表：

```text
combined_s1_control
rigid_body_motion_s1_control
```

scorer 必须先：

1. formal `--require-provenance` estimator replay；
2. strict production-origin/state equivalence；
3. KZ0 baseline reproduction；
4. full-future cohort reproduction；

之后才允许计算 KJ1。

## 3. Causal history implementation

对每个 qualifying control query：

1. 选择该 query 时刻已经可见的 latest production trajectory/source record；
2. 从 source-record history 中选择 `[t0-0.20,t0]`；
3. 拒绝任何 publish/query time 在未来的 record；
4. 若 sample `<4` 或 span `<0.15 s`，KJ1 unavailable；
5. 计算 anchored least-squares jerk；
6. 构造 `0/0.05/0.10/0.15 s` preview；
7. 用最后 preview acceleration ZOH 到 1.0 s shared-feasibility horizon。

所有内部值必须 finite；不存在 clipping/fallback-to-truth。

## 4. Required regression tests

至少覆盖：

- replay query parser 对 field count/nonfinite/duplicate index fail closed；
- history selector 不读取 future record；
- 0.20 s inclusive window 边界；
- `<4` samples unavailable；
- span `<0.15 s` unavailable；
- constant K0 history 得到 zero jerk；
- exact linear K0 acceleration history 恢复 exact jerk；
- KJ1 `τ=0` exact equal current K0；
- forecast 0.15 s 后 ZOH；
- KZ0 baseline exact reproduction contract；
- frozen classification threshold。

## 5. Formal execution

预期命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
source install/setup.bash
python3 scripts/diagnose_deck_motion_kf_acceleration_causal_forecast.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止运行 seed2/3 或新 SITL 来“确认”本阶段结果。

## 6. Completion gate

```text
git diff --check PASS
new Python tests PASS
relevant replay regression PASS
full colcon build PASS
full colcon test PASS
full colcon test-result: 0 errors / 0 failures
result docs synced
NEXT_DEVELOPMENT_PLAN contains only the following unfinished stage
stage committed with clean tree
```

若 KJ1 为 negative/mixed，同样视为阶段完成；不得在同一阶段加入第二个 window/gain/filter 候选。
