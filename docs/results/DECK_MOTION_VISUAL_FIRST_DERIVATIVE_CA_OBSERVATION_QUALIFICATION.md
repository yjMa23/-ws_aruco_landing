# DeckMotion Visual First-Derivative CA Observation Qualification Result

## 1. 冻结结论

```text
VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT
```

本阶段严格只读取 `combined_s1_control + rigid_body_motion_s1_control` 两个 frozen design Bag，不运行新 SITL、不读取 seed2/3、不修改 production estimator/controller。

固定历史 formula：

```text
window_s                 = 0.20
minimum_samples          = 6
minimum_fit_span_s       = 0.15
velocity_observation_std = 0.10 m/s
```

没有 window / R / Q / gain / smoothing / clipping 搜索。

## 2. Provenance

两个 episode 均保持：

```text
strict production replay = 622/622 exact
Python CA vs C++ K0      = PASS
full-future INNER        = 127 / 114 exact
K0 RMSE/shared           = 0.3971666/10, 0.3723672/15
ideal V0                 = frozen RMSE/lag/shared exact
future visual usage      = 0
nonfinite visual source  = 0
```

因此结果不是 source pairing、cohort 漂移或 future leakage 造成。

## 3. Visual deck-velocity source quality

Candidate：

```text
v_rel,visual  = trailing quadratic derivative of recorded p_deck-uav
v_deck,visual = v_rel,visual + current recorded UAV velocity
```

| episode | coverage | RMSE / m/s | P95 / m/s | best lag | source gate |
|---|---:|---:|---:|---:|---|
| combined_s1_control | 99.4647% | 0.15631 | 0.25401 | 0.00 s | FAIL |
| rigid_body_motion_s1_control | 99.4658% | 0.16588 | 0.27725 | 0.00 s | FAIL |

冻结 source-quality gate：

```text
coverage >=95%
RMSE <=0.15 m/s
P95 <=0.25 m/s
best lag <=0.15 s
```

coverage 与 lag均通过，但 combined 的 RMSE/P95略超门，rigid 的 RMSE/P95进一步超门；因此两个 episode均不能把该 source视为达到 V0 measurement architecture所需的可靠 first derivative。

值得保留的局部事实是：visual derivative 的 best lag=`0.00 s`。失败主要不是 delayed information，而是 current-value noise/error magnitude。

## 4. D0 acceleration result

D0 将上述 source以固定 `sigma_v=0.10 m/s` 在每个 production-accepted visual sample后作为同 sample-time 2D Joseph velocity update注入原 9-state CA。

| episode | D0 RMSE / m/s² | D0/K0 | best lag | current-ZOH shared | material gate |
|---|---:|---:|---:|---:|---|
| combined_s1_control | 0.75707 | 1.90617× | 0.30 s | 4/127 | FAIL |
| rigid_body_motion_s1_control | 0.80470 | 2.16103× | 0.30 s | 1/114 | FAIL |

相比 K0，D0 acceleration RMSE不仅没有改善，反而约恶化到 `1.91×/2.16×`；lag仍是 `0.30 s`，shared也从 K0 的 `10/15` 降到 `4/1`。

这与 ideal V0 的强正结果形成清晰对照：**9-state CA velocity-observation architecture本身有 headroom，但当前 simple visual polynomial derivative的 value quality不足，固定现实 trust下会把高频误差注入 acceleration state。**

## 5. 冻结解释

本结果关闭：

```text
existing ArUco relative-position
-> fixed 0.20 s trailing polynomial derivative
-> deck velocity
-> 9-state CA H_v update
```

不得在同一 frozen design Bag上继续：

- 搜索新的 derivative window；
- 缩放 `sigma_v`；
- 调 CA Q/R；
- 新增 smoothing/gain/clipping 来 rescue 同一 candidate。

历史 direct-visual relative-velocity负证据和本阶段 architecture-level负证据现在已经闭合：simple polynomial differentiation既没有形成足够 source-quality，也不能改善 DeckMotion acceleration/readiness信息。

## 6. 下一方向

下一步应转向**独立的高频 first-derivative sensing/input architecture**，而不是继续 estimator-local polynomial derivative tuning。优先先审计 frozen Bag 是否保留可用于 image-space marker-corner / multi-frame pose-twist 估计的图像或检测级 provenance；只有存在足够 raw visual evidence，才允许另行保存理论/构建文档并实现新的视觉 twist source。

如果现有正式 Bag不包含足够 image/corner provenance，则必须先冻结新的 sensor-observable contract，再在 clean commit上生成最小 safe-altitude data；不能从 Ground Truth合成 runtime measurement。

## 7. 安全边界

- Ground Truth只用于 offline source/acceleration scoring；
- production estimator/controller未修改；
- Landing Window/state machine未修改；
- future horizontal twist未授权；
- dynamic relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm继续禁止。

## 8. 回归与交付

```text
visual-derivative math/classification regression = 11/11 PASS
git diff --check                              = PASS
full workspace                                = 514 tests, 0 errors, 0 failures, 0 skipped
```
