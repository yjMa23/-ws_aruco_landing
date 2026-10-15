# Final Thesis Research Target

更新日期：2026-09-12

> 本文件冻结 `/home/j/ws_aruco_landing` 在毕业论文中的最终研究目标与职责。历史 baseline、已完成实验和 `docs/reference/` 中的事实不因本文件被改写。若本文件与旧“继续增强 Relative/PIRMPC”或“仅做预测窗口修补”的后续计划发生冲突，以本文件定义的最终研究目标为准；具体阶段执行仍需遵守 `AGENTS.md` 的理论文档、构建说明、安全门和测试要求。

## 1. 最终目标

本项目作为论文模型驱动主线，最终实现：

> **预测不确定性感知的接触可行着陆窗口规划 + 面向接触点相对状态的冲击约束终端 NMPC。**

目标不是继续修补现有 4-state XY Relative MPC，也不是只判断“甲板当前姿态是否适合下降”，而是闭合下面整条链：

```text
6DoF deck observation / estimation
→ short-horizon prediction
→ horizon-dependent uncertainty calibration
→ closed-loop UAV execution residual qualification
→ contact-feasible touchdown opportunity generation
→ WAIT / COMMIT / RECOVER decision
→ contact-point impact-aware terminal NMPC
→ collective thrust + body-rate setpoints
→ PX4 low-level reuse
→ touchdown / rebound / settle verification
```

## 2. 核心研究目标 A：Contact-Feasible Landing Window

窗口规划必须回答：

> 若无人机在候选未来时刻实际发生接触，在 deck prediction uncertainty 与 UAV closed-loop execution residual 共同作用下，触地状态是否仍能进入安全捕获集合？

方法至少使用：

```text
contact-point relative position
contact-point relative velocity
body-deck relative attitude
body-deck relative angular rate
normal/tangential touchdown speed
prediction age / trusted horizon
closed-loop touchdown-time residual
impact / rebound surrogate
control-authority and path feasibility
```

甲板与 UAV 接触点速度必须使用刚体关系：

```text
v_contact = v_origin + omega × r
```

第一版优先采用 held-out calibration 得到的 horizon/channel-specific uncertainty bounds，以及可解释的 contact/capture surrogate；不把完整多接触 complementarity dynamics 设为前置条件。

正式效果必须同时评价：

```text
false-safe commit
missed feasible opportunity
commit-to-touchdown success
waiting / timeout / recover
window-outside touchdown
post-contact rebound / separation / settle
```

不能通过长期 WAIT 获得表面安全优势。

## 3. 核心研究目标 B：Contact-Point Impact-Aware Terminal NMPC

窗口规划选中 touchdown opportunity 后，终端控制器的目标不是简单跟踪 deck pose，而是将 UAV 送入 safe post-contact capture set。

首选终端状态：

```text
x_terminal = [e_p^D, e_v^D, e_R, e_omega^D]
```

其中：

```text
e_p^D     = contact-point relative position in deck frame
e_v^D     = contact-point relative velocity in deck frame
e_R       = body-deck relative attitude error
e_omega^D = relative angular-rate error
```

首选 PX4 控制边界：

```text
u = [collective thrust setpoint, body-rate setpoint]
```

PX4 rate loop 与 control allocation 继续复用；NMPC 不直接输出 motor command。

终端目标/约束除 tracking 和 control effort 外，必须显式处理：

```text
normal relative touchdown speed
tangential relative touchdown speed
relative attitude error
relative angular-rate error
impact impulse surrogate
rebound / post-impact separation surrogate
```

若后续系统辨识证明 body-rate/thrust lag 对终端误差不可忽略，再把对应低阶 actuator state 加入模型；禁止为了形式复杂度提前堆状态。

## 4. 现有方法的最终定位

以下全部保留为论文 baseline / engineering fallback：

```text
Rule-based moving-target tracking
4-state XY Relative MPC
Prediction-informed Reference + Relative MPC (PIRMPC)
Reactive Landing Window
existing Predictive Landing Window
```

它们不再约束 proposed method 的状态、输入、求解器和 terminal interface。

现有 ArUco、时间对齐、状态估计、预测、GNSS rendezvous、PX4 Offboard、安全恢复等工程链继续复用。

## 5. 必做证据链

最终至少完成：

```text
1. contact-point kinematics / frames / signs qualified
2. 6DoF prediction uncertainty calibrated on held-out data
3. terminal PX4 interface and low-order response model qualified
4. terminal NMPC succeeds with known/qualified deck trajectory
5. center-relative vs contact-point ablation
6. tracking-only vs impact/capture-aware terminal ablation
7. closed-loop touchdown-time/state residual characterized
8. Contact-Feasible Window vs reactive/mean/uncertainty-only windows
9. integrated dynamic touchdown in PX4 SITL
10. robustness + realtime statistics
11. HIL / controlled moving-platform evidence when available
```

关键指标必须包括：

```text
landing success
false-safe commit
missed opportunity
normal/tangential touchdown velocity
relative attitude / angular-rate error
impact / rebound proxy
stable-contact retention / settle time
solver mean / P95 / max
deadline miss
```

## 6. 明确不做或暂不做

主线完成前不默认加入：

```text
new LSTM / Transformer deck predictor
full 6DoF multi-leg frictional complementarity NMPC
RL inside the terminal controller
motor-level custom flight controller
online real-world RL
post-hoc threshold tuning to create superiority
```

## 7. 与 RL 项目的边界

本仓库是论文 proposed model-based method 的权威实现位置。

`/home/j/Isaac_RL_Projects/quadcopter_waypoint` 不重复实现本仓库的 uncertainty-aware landing window 或 terminal NMPC。RL 仓库负责接触仿真可信性、历史 RL baseline，以及在本仓库输出的 feasible candidate set 冻结后才可能进行的 learning-based opportunity selector。

## 8. 当前最近优先级

在进入完整 proposed controller 实现前，按当前项目 `docs/plans/NEXT_DEVELOPMENT_PLAN.md` 已授权范围先完成 prediction uncertainty calibration 和 contact-point/PX4 interface qualification。后续任何算法实现仍必须先建立独立理论文档和构建说明。
