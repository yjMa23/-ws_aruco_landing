# 6DoF 预测不确定性校准契约

## 1. 目的与边界

本文冻结 Phase B 的离线校准问题、数据分离、残差定义、coverage 语义、trusted-horizon 判据和 future online 输出 contract。

本阶段只评估 production-causal `DeckMotionEstimator::predict()` 已记录的预测均值；不修改 BL0/BL1/BL2，不实现 Dynamic Landing Window，不实现 Terminal NMPC，不开放 dynamic descent/contact。

Ground Truth 只允许进入离线 label/evaluator。任何 simulator Ground Truth、future MotionProfile phase 或 evaluator 输出均不得进入 production predictor、online uncertainty state、Landing Window 或 controller。

## 2. 时间、坐标和预测均值

统一定义：

```text
t_obs   = estimator 最后一次 accepted observation sample time
t0      = production trajectory publish / prediction origin time
t_eval  = downstream 使用预测的当前时刻
tau     = prediction horizon relative to t0
t_target= t0 + tau
age     = t0 - t_obs
```

recorded production prediction topic 为：

```text
/landing/deck_motion_shadow/trajectory
trajectory frame_id = uav_origin_ned
joint name          = deck_landing_up
```

其位置均相对 `t0` 时刻 UAV 固定原点，坐标轴平行 PX4 local NED；线速度、角速度是甲板自身 inertial twist，均以 NED 轴表达。未来 Ground Truth label 必须使用同一 `t0` UAV 固定原点构造，禁止用 `t_target` 的 UAV 位置替换 origin。

预测姿态 `R_N^D` 表示 `deck_landing_up -> local NED`。

## 3. 数据 provenance 与 seed registry

Phase B 只允许三个 namespace：

```text
development evidence:
  historical Marine seed 1 / 2 / 3

design calibration:
  seed = 30000 + 100 * scenario_index + replicate

held-out calibration/test:
  seed = 40000 + 100 * scenario_index + replicate
```

`scenario_index` 继承 Phase A：

```text
S0=0, S1=1, S2=2, S3=3, S4=4,
S5=5 rollpitch,
S6=6 combined,
S7=7 rigid_body_motion,
S8-L=8, S8-M=9, S8-H=10
```

当前 Phase B calibration cohort 只使用现有 Marine 预测链已经正式支持的四个 replay-observable 场景：

```text
static            -> S0
rollpitch         -> S5
combined          -> S6
rigid_body_motion -> S7
```

当前 simulator `random_seed` 原生支持 `uint32`，所以不采用 seed 映射：

```text
formal Phase-B seed == simulator random_seed
```

runner 历史上把命令行 choices 限制为 `{1,2,3}` 只是工具限制，不是 simulator 限制。Phase B 必须移除该工具限制，同时保留默认 historical cohort `[1,2,3]`。

`50000+` final controller evaluation namespace 在 Phase B 完全禁止读取、生成或用于选择参数。

首个闭合 calibration cohort 预注册为：

```text
design replicates:  1, 2
held-out replicates:1, 2
```

即每个 split 四场景各 2 个 episode，共 8 episode；两 split 共 16 episode。后续可按同一冻结规则扩大到 replicate 3..20，但不得因为当前结果好坏替换 seed。

## 4. Ground Truth label

离线 evaluator 从：

```text
/simulation/deck/ground_truth
/simulation/uav/ground_truth_pose
/fmu/out/vehicle_local_position_v1
```

恢复 deck Ground Truth、`t0` UAV 固定原点和 local-NED 地理参考。

Ground Truth deck pose/twist 先由 world ENU 转 local NED，再按照现有 evaluator 的 `prediction_truth()` 语义构造：

```text
p_truth_rel^N(t0,tau) = p_D^N(t0+tau) - p_B^N(t0)
R_truth_ND(t0+tau)    = R_N^D(t0+tau)
v_truth_D^N(t0+tau)   = v_D^N(t0+tau)
omega_truth_D^N       = omega_D^N(t0+tau)
```

GT 仅作为 label；prediction candidate generation 只读取 recorded production prediction。

## 5. 必须评分的 quantity

### 5.1 Deck-center position

```text
delta_p_D^N = p_hat_D^N - p_truth_D^N
```

输出：

```text
center_position_norm_m = ||delta_p_D^N||_2
center_position_xyz_m  = signed component bias diagnostics
```

### 5.2 Deck contact-reference position

`CONTACT_POINT_TERMINAL_DYNAMICS.md` 冻结 `r_Dc^D=[0,0,0]`，所以当前 Marine nominal touchdown reference：

```text
p_CD^N = p_D^N + R_N^D r_Dc^D = p_D^N
```

因此当前几何下 contact-reference position residual 与 deck-center position residual 数值相同，但 evaluator 必须保留独立 quantity ID。未来 touchdown offset 非零时不得沿用该等价结论。

### 5.3 Full orientation SO(3)

对预测/真值旋转：

```text
R_err = R_hat_ND^T R_truth_ND
phi   = Log(R_err)
geodesic_error_rad = ||phi||_2
```

禁止逐 quaternion component 评分。

### 5.4 Deck normal

```text
n_hat   = R_hat_ND [0,0,1]^T
n_truth = R_truth_ND [0,0,1]^T
normal_error_rad = acos(clamp(n_hat^T n_truth,-1,1))
```

normal error 不能替代 full SO(3) uncertainty，因为它不约束 yaw。

### 5.5 Linear velocity

```text
delta_v_D^N = v_hat_D^N - v_truth_D^N
linear_velocity_norm_mps = ||delta_v_D^N||_2
```

保留 xyz signed bias diagnostics。

### 5.6 Angular velocity

```text
delta_omega_D^N = omega_hat_D^N - omega_truth_D^N
angular_velocity_norm_radps = ||delta_omega_D^N||_2
```

保留 xyz signed bias diagnostics。

## 6. Four-support contact-point field

为使 calibration 直接覆盖 terminal contact 所需的 lever-arm velocity，使用 X500 四 support geometry。

Body FRD support points：

```text
[-0.125,-0.132,0.227]
[+0.125,-0.132,0.227]
[-0.125,+0.132,0.227]
[+0.125,+0.132,0.227] m
```

理想 touchdown relative orientation：

```text
R_D^{B,*}=diag(1,-1,-1)
```

其 deck-plane canonical support footprint 为：

```text
r_Di^D = projection_xy(R_D^{B,*} r_Bi^B)
       = [r_Bi,x, -r_Bi,y, 0]
```

对每个 support location `i`，prediction 与 GT 都构造相同 deck material point：

```text
p_Di^N = p_D^N + R_N^D r_Di^D
v_Di^N = v_D^N + omega_D^N × (R_N^D r_Di^D)
```

这直接包含 deck angular velocity lever-arm term。

位置 residual：

```text
delta_p_i^N = p_hat_Di^N - p_truth_Di^N
```

速度 residual：

```text
delta_v_i^N = v_hat_Di^N - v_truth_Di^N
```

为了与 future terminal constraints 对齐，把速度 residual 投影到 predicted deck frame：

```text
delta_v_i^Dhat = R_Dhat^N delta_v_i^N
normal_velocity_error_i     = |delta_v_i,z^Dhat|
tangential_velocity_error_i = ||delta_v_i,xy^Dhat||_2
```

horizon quantity 使用四点 worst support：

```text
contact_point_position_m       = max_i ||delta_p_i^N||_2
contact_point_velocity_mps     = max_i ||delta_v_i^N||_2
contact_normal_velocity_mps    = max_i |delta_v_i,z^Dhat|
contact_tangential_velocity_mps= max_i ||delta_v_i,xy^Dhat||_2
```

注意：这里校准的是 deck material-point field prediction uncertainty，而不是 UAV future state/control uncertainty。未来 terminal relative velocity 还需在 Phase C/E 合并 UAV model/control uncertainty。

## 7. Residual summary

每个 quantity、horizon、episode/scenario/matrix 至少输出：

```text
attempted sample count
valid sample count
coverage
signed bias（vector channel）
RMSE
P50/P90/P95/P99
max
worst episode
worst scenario
invalid count
stale count
tail violation count
```

Bag 末端没有 `t0+tau` GT 的样本必须计入 `future_gt_unavailable`，不得静默加入 valid denominator。

## 8. Uncertainty candidate 1 — existing estimator covariance

现有 covariance 只作为待检验 candidate，Phase B 开始时状态仍为：

```text
translation covariance = DIAGNOSTIC_ONLY
rotation covariance    = ANGULAR_MOTION_TAIL_ALARM_ONLY
```

为了公平比较 future horizon，offline replay 在与 production trajectory 相同 origin 导出完整：

```text
P_T(t_obs) in R^(9x9) for [p,v,a]
P_R(t_obs) in R^(9x9) for [theta,omega,alpha]
```

然后使用与 `DeckMotionEstimator` 一致的 CA transition/process noise，从 `t_obs` 传播到 `t0+tau`：

```text
P_q(t0+tau)=F(dt) P_q(t_obs) F(dt)^T + Q(dt)
dt = age + tau
```

`Q` 使用冻结 estimator 参数：

```text
linear_jerk_std_mps3
angular_jerk_std_radps3
```

对 3D state block 的 nominal 95% Gaussian ellipsoid candidate 使用：

```text
r_cov95 = sqrt(chi2_3(0.95) * lambda_max(P_block))
chi2_3(0.95) = 7.814727903251179
```

这是把 95% ellipsoid 外包成 Euclidean ball 的保守 radius；仅当 covariance/statistical model 被 held-out coverage 支持时才能称为 calibrated/probabilistic。否则结果仍标记 `UNCALIBRATED_COVARIANCE`。

orientation 使用 propagated rotation error-state position block；normal candidate 只能继承 full SO(3) radius 作为保守上界，不能把 quaternion component variance 直接评分。

四 support-point covariance 只做保守传播诊断，不作为默认最终表示：

```text
position radius <= r_p + ||r_i|| r_R
velocity radius <= r_v + ||r_i|| r_omega
                 + ||omega_hat|| ||r_i|| r_R
```

最终是否采用直接 contact calibration 由 held-out width/coverage 对比决定。

## 9. Uncertainty candidate 2 — empirical horizon quantile

对每个 quantity `q`、离散 horizon `tau`，只在 design set 收集 scalar score：

```text
s_q = quantity-specific nonnegative residual defined above
```

冻结：

```text
alpha = 0.05
empirical bound b_emp(q,tau) = linear-interpolated design P95(s_q)
```

position/orientation/linear velocity/angular velocity 不共享 score 或 bound。

## 10. Uncertainty candidate 3 — split-conformal finite-sample quantile

同一 design residual score，冻结：

```text
alpha = 0.05
n = number of valid design scores at (q,tau)
k = ceil((n+1)*(1-alpha))
k = min(k,n)
b_conf(q,tau) = k-th ordered score
```

该实现不训练额外 predictor，因此 design residual 本身就是 calibration split；held-out set只允许执行一次最终 coverage evaluation。

由于同一 episode 内 time-series residual 有相关性，Phase B 不把该 origin-level conformal bound 宣称为严格 iid finite-sample trajectory guarantee。coverage semantics 明确写为：

```text
CALIBRATED_EMPIRICAL_MARGINAL_ORIGIN_COVERAGE
```

同时按 episode/scenario 报告 coverage，防止 pooled sample 数掩盖系统性 under-coverage。

## 11. Held-out promotion 与 trusted horizon

所有 candidate 的 score/bound definition、`alpha=0.05`、horizon grid、dataset split 和判据必须在读取 held-out 数值前冻结。

最终 production uncertainty representation 优先选择满足 gate 且 bound width 更窄/语义更直接者。covariance 若未通过，不允许为了保留 covariance 接口而事后 rescale。

对每个 quantity `q`、每个 horizon `tau`，chosen representation 的 held-out gate 为：

```text
valid coverage >= 0.95
matrix empirical bound coverage >= 0.95
each scenario empirical coverage >= 0.93
no INVALID/STALE sample counted as covered-safe
```

`trusted horizon H_q` 是从 `tau=0` 开始连续通过上述 gate 的最大离散 horizon。若某个中间 horizon fail，则更远 horizon即使偶然 pass也不恢复 trusted 状态。

如果某 quantity 在 `tau=0` 都未通过：

```text
status = NOT_CALIBRATED
trusted_horizon = 0
```

Future Dynamic Landing Window 对 `NOT_CALIBRATED` 或 `tau > H_q` 必须 fail closed。

## 12. Tail、INVALID 与 STALE

### 12.1 VALID

必须同时满足：

```text
recorded production prediction exists
prediction origin/time order valid
all required fields finite
quaternion valid
GT label available for offline scoring
online contract所需 channel calibration status = CALIBRATED
age within qualified maximum age
horizon <= quantity trusted horizon
not TAIL_OR_OOD
```

### 12.2 INVALID

包括：

```text
missing required channel
nonfinite state/covariance
invalid quaternion
origin mismatch
time regression
frame/unit mismatch
estimator prediction invalid
```

离线计数，online 不能产生 safe candidate。

### 12.3 STALE

Phase B 首版不引入 age-conditioned rescue。冻结：

```text
maximum_calibrated_prediction_age_s = design/held-out 中通过 calibration 的 age envelope upper bound
age above bound => STALE
```

若不能从 cohort 得到稳定 age envelope，则保持 `NOT_CALIBRATED`，不能把 horizon缩短后默认安全。

### 12.4 TAIL_OR_OOD

当前 rotation covariance tail alarm可作为 online OOD candidate，但它不是 calibrated uncertainty radius。

Phase B evaluator另外把 held-out residual `s_q > chosen_bound(q,tau)` 记为 `tail_violation`。这类离线 tail label不得反向进入同一 episode 的 online decision。

## 13. Future online output contract

Phase B 完成后供 Dynamic Landing Window / Terminal NMPC 消费的 contract 至少为：

```text
prediction_origin_time
last_observation_time
prediction_age
mean trajectory points by tau

per quantity and tau:
  uncertainty_representation_id
  uncertainty_radius_or_set
  nominal_coverage
  coverage_semantics
  trusted_horizon
  calibration_dataset_id
  calibration_dataset_hash
  calibration_version

status:
  VALID
  INVALID
  STALE
  TAIL_OR_OOD
  NOT_CALIBRATED
```

不同 quantity 可以有不同 `H_q`。

```text
UNKNOWN != SAFE
```

任何 required quantity 超 trusted horizon、缺失、stale、invalid、tail/OOD 或 NOT_CALIBRATED，future production COMMIT 必须关闭。

## 14. Ground Truth leakage audit

Phase B 实现必须满足：

```text
GT subscriber added to production package = 0
GT field added to predictor input          = 0
GT used to generate candidate mean         = 0
GT used to generate online uncertainty     = 0
GT used by controller/window/state machine = 0
```

新增 GT 读取只能位于 offline evaluator Python path；C++ replay helper仍只重放 recorded production inputs并导出 estimator internal state/covariance。

## 15. Phase B completion rule

只有以下全部成立才可把 quantity 标记为 `CALIBRATED`：

```text
design/held-out strict split
formal seed/provenance registry frozen
same-origin mean/GT scoring complete
orientation uses SO(3)
contact lever-arm field scored
chosen bound has explicit 95% marginal-origin semantics
held-out matrix/scenario gates pass
trusted horizon frozen
invalid/stale/tail fail closed
GT online dependency = 0
50000+ final seeds unused
```

某 channel 不通过时保持 `NOT_CALIBRATED`；不得放宽 terminal safety threshold，也不得为了 Phase B 全绿修改 calibration target。
