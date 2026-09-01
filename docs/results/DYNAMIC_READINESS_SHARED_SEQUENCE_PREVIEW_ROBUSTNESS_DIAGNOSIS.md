# Dynamic Readiness Shared-Sequence Preview Robustness Diagnosis

## 1. 冻结结论

本阶段严格只读取两个既有 active-control seed1 design Bag，不运行新 SITL、不读取 seed2/3、不修改 production controller、Landing Window 或 control limits。

冻结结论：

```text
SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT
```

对 full-future INNER cohort，actual-future disturbance 与 `H` 秒 GT prefix + ZOH forecast 必须共享同一 legal `u[0..19]`。预注册 horizon：

```text
H={0.00,0.10,0.20,0.30,0.40,0.55,0.70,1.00}s
```

结果：

```text
SH50 = 0.00 s
SH80 = 0.20 s
SH90 = 0.20 s
```

因此只需 `0.20 s` perfect disturbance preview，就可以让两个 design scenario 的 forecast/actual feasible-control sets 都恢复到 `>=90%` overlap；该时尺度显著小于当前 horizontal-position trusted horizon `0.55 s`。

这不等于 future horizontal acceleration 已可用于 production。GT preview 仍是纯 offline oracle。下一步必须用**现有在线 DeckMotionEstimator / trajectory predictor**的真实 causal forecast 替换 GT preview，检查 0.20 s forecast quality 与 shared-control-set overlap。

## 2. Provenance gate

H=0 必须复现上一阶段：

```text
combined = 83
rigid    = 75
```

H=1.00 必须复现 full-future cohort：

```text
combined = 127
rigid    = 114
```

实际全部精确复现，PASS。

## 3. combined_s1_control

| H / s | shared feasible | shared/full-future |
| ---: | ---: | ---: |
| 0.00 | 83/127 | 65.35% |
| 0.10 | 98/127 | 77.17% |
| 0.20 | 126/127 | 99.21% |
| 0.30 | 127/127 | 100.00% |
| 0.40 | 127/127 | 100.00% |
| 0.55 | 127/127 | 100.00% |
| 0.70 | 127/127 | 100.00% |
| 1.00 | 127/127 | 100.00% |

## 4. rigid_body_motion_s1_control

| H / s | shared feasible | shared/full-future |
| ---: | ---: | ---: |
| 0.00 | 75/114 | 65.79% |
| 0.10 | 89/114 | 78.07% |
| 0.20 | 114/114 | 100.00% |
| 0.30 | 114/114 | 100.00% |
| 0.40 | 114/114 | 100.00% |
| 0.55 | 114/114 | 100.00% |
| 0.70 | 114/114 | 100.00% |
| 1.00 | 114/114 | 100.00% |

## 5. 解释

证据链现在进一步收敛：

1. full-future INNER 证明 frozen control limits 下存在 structural headroom；
2. H=0 ZOH forecast model 几乎总是可行，但与 actual future 的 shared set 只有约 65.5%；
3. 只增加到 0.10 s preview，shared overlap 仍只有约 77–78%；
4. 增加到 0.20 s 后，combined/rigid 立即达到 `99.21%/100%`。

因此 disturbance forecast mismatch 的关键时间尺度约为 **200 ms**，不是 0.55–1.0 s 的长预测。下一步不应继续扩大 preview horizon，而应审查已有 online predictor 在前 0.20 s 的水平 acceleration forecast 是否足够准确、因果且可用。

## 6. 禁止错误外推

本结果不授权：

- future GT acceleration runtime input；
- future horizontal acceleration production use；
- 直接实现 readiness-constrained MPC；
- 复活此前失败的 trajectory-MPC/soft-envelope 参数版本；
- 修改 `0.15 m / 0.15 m/s / 1.00 s` Landing Window；
- 增加 acceleration/slew limits；
- dynamic descent/contact。

只有在线 predictor 0.20 s forecast qualification 通过，才允许另立最小 shadow control-sequence candidate 计划。

## 7. 回归

```text
python classification tests = 2/2 PASS
git diff --check            = PASS
full workspace              = 497 tests, 0 errors, 0 failures, 0 skipped
```
