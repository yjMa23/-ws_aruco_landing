# DeckMotion Ideal Relative-Position Measurement Information Upper-Bound Diagnosis Theory

## 1. 问题定义

DeckMotionEstimator translation state 为：

```text
x = [p_deck_rel, v_deck, a_deck]
```

其中 position 是 `deck-uav` relative position，velocity/acceleration 是 deck 自身 NED motion。production mean propagation 在每次 accepted update 前先执行 CA state transition，再扣除 UAV origin displacement：

```text
p_rel^- = p_rel,k-1 + v_k-1 dt + 0.5 a_k-1 dt²
          - 0.5 (v_uav,k-1 + v_uav,k) dt
```

随后只用 relative-position measurement 更新 translation state。

当前 K0 acceleration 的 zero-lag RMSE 约 `0.397/0.372 m/s²`，并与约 `0.30 s` earlier truth 显著更一致。Singer model class 没有消除该 lag。因此需要区分：

1. 输入的 ArUco relative-position value 本身是否带来足够大误差，使 acceleration state 被迫滞后；
2. 即使 measurement value 完全理想，production measurement trust / filter bandwidth 是否仍然导致 lag；
3. 即使位置 value 与 trust 都理想，当前 position-only sampled information 是否仍不足以恢复 readiness 所需 current acceleration。

## 2. 坐标与时间语义

Ground Truth 来源：

```text
/simulation/deck/ground_truth
/simulation/uav/ground_truth_pose
```

二者 world horizontal 坐标为 ENU：

```text
x_world = East
y_world = North
```

DeckMotionEstimator horizontal NED relative position 因此为：

```text
p_rel,N = y_deck - y_uav
p_rel,E = x_deck - x_uav
```

相对位置不依赖任意 local geodetic origin，因此无需把 absolute Gazebo world position 再映射到 WGS84/local-NED 原点。

formal estimator `INPUT.sample_time_s` 与 simulation Ground Truth `header.stamp` 处于同一 simulation-time basis。oracle measurement 在该时间基准上插值得到同一时刻的 physical relative position。

Ground Truth bag receipt time 不用于生成 oracle measurement，因为 simulation truth 的 rosbag receipt epoch 与 estimator simulation sample time 不是同一数值域。

## 3. Baseline CA dynamics

每轴 CA continuous model：

```text
p_dot = v
v_dot = a
a_dot = w_j
```

white jerk spectral intensity：

```text
q_j = linear_jerk_std_mps3²
```

exact discrete transition：

```text
F = [[1, dt, 0.5 dt²],
     [0, 1,  dt],
     [0, 0,  1]]
```

process covariance：

```text
Q = q_j * [[dt^5/20, dt^4/8, dt^3/6],
           [dt^4/8,  dt^3/3, dt²/2],
           [dt^3/6,  dt²/2, dt]]
```

三轴 block layout 与 production C++ 完全一致。

## 4. Formal accepted-sequence semantics

本阶段不让 oracle candidate 自己决定 observation 是否接受。原因是目标是隔离 measurement-information 影响，而不是把“更干净的 measurement 导致不同 reject sequence”混进结论。

因此先运行 production C++ formal replay，读取每个 INPUT 对应 update status：

```text
INITIALIZED
UPDATED
REINITIALIZED
REJECTED
```

Python CA replay严格复用该 status sequence：

- `INITIALIZED/REINITIALIZED`：用对应 candidate measurement 初始化；
- `UPDATED`：执行完全相同的 CA propagation、UAV origin compensation 和 Kalman position update；
- production rejected input：candidate 同样不更新。

Recorded-input Python CA replay必须先复现 C++ underlying K0，才允许使用 ideal measurement。

## 5. O1：Ideal value / production covariance

对每个 formal INPUT，只替换：

```text
z_N <- p_deck,N^GT(t_k) - p_uav,N^GT(t_k)
z_E <- p_deck,E^GT(t_k) - p_uav,E^GT(t_k)
```

以下保持 recorded/production：

```text
z_D
orientation
marker id
sample time
UAV velocity input
R_horizontal
R_vertical
F/Q
initial covariance
maximum sample dt
accepted status sequence
```

因此 O1 仅移除 horizontal measurement value error。

若 O1 大幅恢复 current acceleration，说明当前 camera/ArUco position value quality 是主要信息瓶颈。

## 6. O2：Ideal value / near-exact horizontal trust

O2 与 O1 唯一区别：

```text
sigma_horizontal = 1e-6 m
```

这是 offline information upper bound，不是参数 tuning。它近似回答：

```text
如果当前 sample time 上的 horizontal position 被视为几乎精确，
CA position-only state 是否有足够 bandwidth 恢复 current acceleration？
```

vertical measurement std 保持 production，因为本阶段只研究 horizontal acceleration/readiness。

## 7. Lag 与 control-overlap 语义

对每个 candidate source `a_hat(t)` 继续使用固定 lag grid：

```text
L = {0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30} s
```

比较：

```text
RMSE_l = RMSE(a_hat(t), a_GT(t-l))
```

best lag 是该 grid 上最小 RMSE 的最小 lag。

control relevance 不只看 acceleration RMSE。对 full-future INNER cohort，candidate current acceleration 作为 1 s ZOH disturbance forecast，与 actual future disturbance 共用同一 legal control sequence，调用 frozen shared-sequence LP gate。该 count 直接衡量 candidate 是否把 acceleration improvement 转化成现有控制约束下的可用 overlap。

## 8. Attribution gate 解释

Material recovery 要求：

```text
RMSE ratio <= 0.60
best lag <= 0.15 s
shared count >= 2 * K0 shared
```

这是 attribution gate，而不是 production promotion gate。它故意要求显著变化，避免把少量 RMSE 波动误判成根因。

### O1 pass

说明无需改变 production measurement covariance/F/Q，仅把 horizontal position value 理想化就能恢复。根因主要在 measurement value quality。

### O1 fail, O2 pass

说明理想 position value 仍被当前 position update bandwidth 显著压制；只有 near-exact trust 才恢复。根因指向 measurement calibration / filter bandwidth，而不是 Singer/periodic model class。

### O2 fail

说明即使 position value 与 trust 均为理想上界，当前 sampling + position-only CA path 仍没有足够 current acceleration information。继续在同一输入上微调局部 observer 的价值很低。

## 9. 失效与边界

该 diagnosis 不证明真实传感器可达到 O1/O2，也不授权把 Ground Truth、near-zero R 或任何 oracle quantity接入 runtime。

它只回答 information-source attribution。

以下仍不在本阶段范围：

- 修改 ArUco detector；
- 修改相机频率/分辨率；
- 新传感器融合；
- production R/Q tuning；
- Landing Window threshold；
- dynamic descent/contact。
