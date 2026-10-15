# 独立离线恢复命令的连续增量约束

2026-10-12，编码前理论及构建合同。仅 known-synthetic、ROS-free 离线，不接 PX4/ROS，不解除 SITL、在线接管、动态接触、正式采集、实机禁令。原 native 控制、冻结基线、原所有 FAIL 不改。

## 问题、I/O 与假设

最新 `CONTACT_VALIDATED_REFINEMENT_VALIDATION` 的 19 段恢复中，42 个实际小步 path 负样本来自 full 五运动及 A-UNC HEAVE 首 30 ms 恢复：实际已采用推力约 20.17–20.25 N，收到 POSITION 反馈后 native 原请求约 15.85–15.87 N，变化约 −4.30–−4.40 N，超过原 3 N 门。旧 20 ms 缓存继续保持按原协议授权，不刷新来源/采用时间。

输入：实际最近采用 `a=[T(N),ω_FRD(rad/s)]`、当前原 native 请求 `r`、下一 ZOH 保持时长 `dt∈(0,.05] s`、独立 POSITION 恢复反馈确认。输出：独立 `RECOVERY_GOVERNOR` 的物理控制或 nullopt。函数无 native 积分、owner、时钟、发布、采用或 plant 副作用。原 native 请求始终保存，不能将新控制称作原 native 通过。

坐标和时间沿原 COM NED、Hamilton FRD→NED、synthetic epoch20260923。native 测量由当前实际 COM 状态及实际旧控制按原 `shift_rigid_body_point` 转为 B；GT 只进入显式离线预测输入、传感器仿真和独立评价。当前 native 仍是 ideal body-rate / 29.43 N 映射的合成执行源，无真实 rate-loop 或接口资格。

## 控制构造与推导

复用原 path39 的绝对界 `l=[0,−1.5,−1.5,−1.5]`、`h=[30,1.5,1.5,1.5]` 与每 50 ms 增量 `s=[3,.15,.15,.15]`。设 `d=s·dt/.05`，定义每维可行闭区间：

`L_i=max(l_i,a_i−d_i), U_i=min(h_i,a_i+d_i)`。

独立新控制为最小改动问题 `min_u 1/2 ||u−r||² s.t. L≤u≤U` 的唯一解：`u_i=min(U_i,max(L_i,r_i))`。目标可分离，各维区间内驻点为 r，区间外最近端点即解。因为 0<dt≤.05，有 `|u−a|≤d≤s`、l≤u≤h；首 .03s 更严格得到 ΔT≤1.8 N、Δω≤.09 rad/s，不放宽原每周期门。使用原数学量，无调参搜索/新增可配置门限。

a 必须有限且已在原绝对控制域；r 有限且正推力；dt 合法且缩放后非零；反馈未确认或非法输入拒绝，零新控制/零直接 plant 推进。可行 previous 保证各区间非空。新控制仅处理控制绝对/增量约束；它不声称当前/未来几何或整个 path39 自动可行，实际所有39门和 precontact gap/几何下界由独立执行器逐小步检查。任何负值保留失败，不允许 ACK。实际恢复必须在原 .8s 预算内相对原故障状态上升≥.05m、vz<0，并完整通过本次路径；否则 ABORT。

原 native desired q 只是原请求的内部量，不能冒充新控制实际参考。恢复阶段创建参考沿独立旧参考按实际采用 body-rate 积分；重新 COMMIT 必须重新冻结 actual command/creation/reference。

## 模块与验收

新增 test-only `test/contact_slew_recovery_offline/slew_recovery_control.hpp` 为无状态函数；主共同任务仅由独立默认 OFF 编译开关启用并只在 proposed 的确认恢复边界调用。原 native、Rule/Relative/PIRMPC/relative-descent 实现及参数保持。

先固定最新恢复源文件 SHA、19 个反馈后初态/previous/原目标和全部42旧负样本。专用模块重放的POSITION目标按原记录固定，仅actual状态/native/control重新生成；主runner另验因果目标和完整owner/task闭环。单测：边界、缩短保持时长、最小距离投影、输入拒绝、首/后继增量。离线连续测试在原实际反馈后初态开始，重新计算 native 请求并采用新控制，持续到真实恢复 checkpoint 或原有限 .8s 到期；不得将原状态当后继新状态。逐 .005s 记录 state/u/request/previous/39/42/gap、事件与完整 controller timing；独立 Python 重建 native float 与投影、COM→B、RK4/解析 ZOH、所有39/42、恢复门。独立回放不调用 tested binary/native/solver。

精度沿原门：path39≥−1e−8、实际 gap>0、plant/metric≤1e−10、point≤1e−12、native float≤5e−5。50ms完整API miss独立计数。新短恢复模块通过不证明完整共同任务、WAIT 重选/重新 COMMIT、一般 lag、真实反馈/唯一 owner、实际接触、冲击/反弹/settle；主任务必须另行接入及全任务独立验收。原42 FAIL作为明确负对照永远保持。

## 构建与复现

工具沿已有指南：C++17、GCC/CMake、Eigen3、GTest、Python3+NumPy、原 PX4 源 SHA/默认参数；不新增依赖。从项目根传入路径，无用户目录硬编码。先运行专用 Python 的 `--emit-fixture`，只读原 `--frozen` cases 并与 `--manifest` 原封存逐文件 SHA 核验，生成独立 `--output` fixture header 与证据 JSON。

```
python3 src/aruco_precision_landing_cpp/test/contact_slew_recovery_offline/test_slew_recovery_reference.py --emit-fixture --frozen "$FROZEN_CASES" --manifest "$FROZEN_MANIFEST" --output "$FIXTURE_HEADER"
cmake -S src/aruco_precision_landing_cpp/test/contact_slew_recovery_offline -B "$RECOVERY_BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DPX4_SOURCE="$PX4_SOURCE" -DFROZEN_RECOVERY_HEADER="$FIXTURE_HEADER" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$RECOVERY_BUILD" --parallel 2
ctest --test-dir "$RECOVERY_BUILD" --output-on-failure
```

每次开发/独立 Release 使用新空目录，fixture 与 raw 保存在仓库外 `/var/tmp`，命令/环境/退出码/日志/配置/source与依赖SHA保存到独立RUN。根/包README、操作指南由主任务检查，同步系统总览/下一计划由主任务统一执行。原结果/dirty/index/HEAD不覆盖；不 stage/commit/push。
