# DeckMotion Raw GNSS Velocity Source Qualification Result

## 1. 结论

冻结：

```text
RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT
```

本阶段只读取既有 clean design Bag：

```text
combined_s1_control
rigid_body_motion_s1_control
```

没有运行新 SITL，没有读取 seed2/3，没有修改 production estimator/controller。

## 2. 关键 provenance

两个 episode 均保持：

```text
strict production replay = 622/622 exact
Python CA vs C++ K0      = source-level exact
full-future INNER        = 127 / 114
K0 RMSE                  = 0.3971665641 / 0.3723672141 m/s²
K0 shared                = 10 / 15
```

上一阶段 ideal V0 也精确复现：

```text
combined: RMSE=0.082527282 m/s², lag=0.15 s, shared=63
rigid:    RMSE=0.085869357 m/s², lag=0.15 s, shared=54
```

wall/system bag-time 到 ROS callback-time 的 formal mapping offset span：

```text
combined = 3.722 ms
rigid    = 3.985 ms
```

均通过预注册 `<=10 ms` mapping-stability gate。

## 3. 实际 GNSS profile 审计

两份 `manifest.json` 均明确记录：

```text
gnss_profile = ideal
```

因此本阶段 raw `/deck/gps/velocity` 并不是 noisy profile，而是一个更强的 rate/timing upper bound。

raw GNSS horizontal value相对 physical deck Ground Truth：

| episode | records | RMSE | P95 | max |
|---|---:|---:|---:|---:|
| combined | 236 | `0.000 m/s` | `0.000` | `0.000` |
| rigid | 236 | `0.000 m/s` | `0.000` | `0.000` |

所以本阶段失败不能归因于 velocity value accuracy。

## 4. Causal source age

对 formal accepted visual INPUT，只允许选择：

```text
latest GNSS record with gnss_bag_time <= visual_input_bag_time
```

future receipt usage=`0`，availability=`100%`。

### combined

```text
sample age mean/P50/P95/max
= 0.0860 / 0.0860 / 0.1760 / 0.1840 s

mapped release age mean/P50/P95/max
= 0.0995 / 0.0990 / 0.1896 / 0.1976 s
```

### rigid

```text
sample age mean/P50/P95/max
= 0.0862 / 0.0880 / 0.1760 / 0.1840 s

mapped release age mean/P50/P95/max
= 0.0998 / 0.1011 / 0.1897 / 0.1977 s
```

说明 5 Hz source在 visual update时通常已有约 `0.09 s` sample age，P95约 `0.176 s`。

单条 GNSS measurement只允许做一次 Kalman velocity update：

```text
combined unique GNSS updates = 156
rigid unique GNSS updates    = 156
duplicate measurement update identity = 0
```

被高频 visual INPUT重复选中的旧 GNSS record分别 `778/780` 次，只记录 availability，不重复注入 measurement。

## 5. G0 acceleration-level结果

G0：

```text
production recorded position/UAV-origin CA
+ latest causally received raw ideal GNSS velocity
+ each GNSS record update once
+ fixed sigma_v = 0.10 m/s
```

结果：

| metric | combined | rigid | gate |
|---|---:|---:|---:|
| availability | `100%` | `100%` | `>=95%` PASS |
| future usage | `0` | `0` | `0` PASS |
| current acceleration RMSE | `0.15737 m/s²` | `0.16745 m/s²` | - |
| RMSE/K0 | `0.39623` | `0.44970` | `<=0.60` PASS |
| best lag | `0.25 s` | `0.30 s` | `<=0.15 s` **FAIL** |
| current-ZOH shared | `51/127` | `46/114` | `>=20/30` PASS |

因此两个 episode 都只有 lag gate失败。

## 6. 归因

该结果比“GNSS噪声太大”更明确：

1. raw velocity value在这两份 frozen Bag中就是理想 Ground Truth value；
2. availability=`100%`；
3. RMSE与shared-control headroom都显著改善；
4. 唯一稳定失败项是 phase lag；
5. source nominal 5 Hz，在 visual INPUT上的 sample age P95约 `0.176 s`；
6. latest-value、arrival-time update无法恢复 ideal same-sample V0的 `0.15 s` lag。

因此冻结：

```text
RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT
```

不能通过降低 R、重复注入同一 measurement、平滑、extrapolation 或事后 delay compensation救结果。

## 7. 与历史 fixed-lag GNSS 结果的区别

仓库已有 `analyze_delayed_gnss_velocity_fusion.py`，但其对象是 6-state constant-velocity `TargetStateEstimator`，评价目标是 deck velocity P95；它并没有验证当前 9-state `DeckMotionEstimator` CA acceleration path。

因此下一步若继续，只允许单独预注册：

```text
GNSS velocity header-sample-time fixed-lag/OOS update into DeckMotion CA replay
```

目标是回答：当 measurement已经 causally release后，把它插回真实 header sample time并重放到当前 visual state，是否能恢复 ideal-V0的 acceleration lag/headroom。

不得直接复用旧 CV fusion结论，也不得调 fusion alpha。

## 8. 安全边界

继续禁止：

- production GNSS velocity source switch；
- GNSS进入 final precision landing hard threshold；
- dynamic descent/contact；
- future horizontal Ground Truth；
- `NAV_LAND` / automatic Disarm；
- seed2/3/new SITL。

## 9. Regression

raw-GNSS causal selector/mapping/single-update/classification regression=`12/12 PASS`。

完整 workspace regression=`512 tests, 0 errors, 0 failures, 0 skipped`。
