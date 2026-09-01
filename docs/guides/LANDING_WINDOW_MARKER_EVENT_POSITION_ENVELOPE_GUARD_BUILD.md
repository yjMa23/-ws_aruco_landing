# Landing Window Accepted-Marker Position Envelope Guard 构建与验证

## 1. 阶段范围

本阶段只做 offline qualification，不修改 production node/YAML/launch，不新增 SITL。

理论定义：

```text
docs/reference/LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD.md
```

## 2. 复用已有 evaluator

优先复用：

```text
scripts/evaluate_landing_window_split_channel_causal_safety_guard.py
```

保持：

- baseline replay contract；
- frozen velocity `T_v=0.20 s`；
- Ground Truth scoring；
- design/held-out split；
- promotion thresholds。

不复制一套不同的 Landing Window replay。

## 3. 新 position candidate

新增 accepted-marker event preprocessing：

1. 对每个 marker event，用 causal PX4 local position 计算 `e_raw(k)`；
2. 在最近固定 `0.10 s` event window 上计算 `e_env(k)=max(e_raw)`；
3. control query 使用 latest-before envelope event；
4. latest event age `>0.20 s` 时 candidate invalid；
5. 生成 `baseline<=0.15 && envelope>0.15` evidence；
6. 沿用 frozen dwell grid 做 persistence replay。

## 4. 实现落点

新增：

```text
scripts/evaluate_landing_window_marker_event_position_envelope_guard.py
src/aruco_precision_landing_cpp/test/test_landing_window_marker_event_position_envelope_guard.py
```

也允许从 split-channel evaluator import 通用 `GuardSample`、`replay_window`、`persistent_flags`、promotion helpers；不得修改其已冻结输出语义。

## 5. Event-envelope contract

### 5.1 latest-before

所有 marker/local pairing：

```text
sample_time <= query_time
```

禁止 nearest-future。

### 5.2 envelope window

固定：

```text
W_env = 0.10 s
```

边界语义：

```text
t_k - 0.10 <= t_j <= t_k
```

### 5.3 event gap

不新增可调 max-gap 参数。envelope 只按 receipt-time window 自然淘汰旧 event；control query 仍受 `marker age <=0.20 s` 约束。

## 6. Design-only selection

只允许：

```text
T_p ∈ {0.10,0.15,0.20,0.25,0.30}s
```

mandatory target 是 frozen speed-veto 后的 horizontal false-open：

```text
~1788229560.994 s
```

对每个 dwell 输出：

- mandatory hit；
- design availability；
- design true-safe false-veto aggregate/per-episode；
- pass/fail。

选择最大 passing dwell。

## 7. Held-out

六个 held-out Bag 上输出：

```text
position availability
position true-safe false-veto
position replay false-open
combined replay with frozen velocity T_v=0.20s
GT-valid open retention
baseline replay contract
```

## 8. 测试

新增测试至少覆盖：

1. causal envelope never uses future event；
2. 0.10 s window includes boundary；
3. envelope >= current raw value；
4. alternating raw values can be bridged by envelope without future data；
5. marker age >0.20 invalid；
6. dwell selection remains design-only and chooses largest passing；
7. frozen velocity dwell remains exactly 0.20 s；
8. combined replay remains veto-only；
9. nonfinite input rejected。

## 9. 验证顺序

```text
unit tests
-> PRIMARY mandatory replay
-> design selection
-> held-out static/rollpitch
-> held-out dynamic seed2/3
-> combined replay with frozen velocity T_v=0.20s
-> full workspace regression
-> docs sync
-> commit
```

## 10. 退出门

PASS：

```text
LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_SUPPORTED_FOR_SHADOW_DESIGN
```

FAIL：

```text
LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED
```

不允许本阶段调 `W_env`、0.15 m 阈值、marker max age、dwell grid 或 velocity guard。
