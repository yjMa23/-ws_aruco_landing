# Runtime Control Ownership — 离线软件验证

日期：2026-09-18。范围：主目录真实 DevSpace checkout 的 C++17 软件契约、合成输入、可控时钟、离线回归与源码审计。没有运行 PX4、Gazebo、ROS 飞行节点、实时控制 harness、capture/calibration 或 held-out 实验。

```text
OFFLINE_RUNTIME_CONTRACT_PASS
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
```

两项结论同时成立。软件资格不等于真实命令已发送/采用、实际唯一所有权、无空窗切换、物理输入域或飞行恢复已通过。本轮不授权 Q1、terminal takeover、Dynamic Window COMMIT 或动态下降/contact。

## 1. 仓库与继承工作

主目录 `/home/j/ws_aruco_landing`，分支 `feature/predictive-landing-window`，开始 HEAD `04c0f64477ae5caeeb04ae0f60b4be50b55d441e`。没有 reset、整分支 merge/cherry-pick 或 push。

开始时已有未提交 ownership 实现、66-case 测试和历史失败产物。本次先重新读取并保护现场，再实际重跑这 66 个 case；随后新增 4 个可编译的行为失败复现，修复 observed 缓存过期缺陷，重新运行最终测试并同步文档。不能把全部实现或 70 个 case 都称为本次续执行从零编写；相对起始 HEAD，这些 ownership 源码/测试仍是新交付。

参考工作树 `/home/j/.devspace/worktrees/ws_aruco_landing-f5b8a5be`，分支 `feature/contact-terminal-foundation`，HEAD `d3789b5184683a89bdc08100c8cc79146592d2ca`，只读，不在其中生成产物。其历史 untracked build/install/log 不作为本次测试证据。

## 2. 选择性参考与真实来源

以下路径相对于参考工作树；源码位于 `src/aruco_precision_landing_cpp/`。

| 文件/实际最后修改提交 | 采用的内容 | 明确未导入 |
|---|---|---|
| `include/aruco_precision_landing_cpp/terminal_interface_supervisor.hpp`、`src/terminal_interface_supervisor.cpp`；`dc50b06512f33a296195370bb6f1cbbb43f43333` | 独立 source/state/feedback/heartbeat 年龄、锁存与独立恢复语义 | 五态状态机、compatibility alias、可独立决策的第二套 API |
| `test/terminal_interface_supervisor_test.cpp`；`8716a9930ea1ac7dd9e1d8158a8dbf18da1e6ef9` | heartbeat 不刷新 command、恢复不依赖 solver、显式清锁存场景 | 以本地赋值替代真实 feedback 的运行结论 |
| `include/aruco_precision_landing_cpp/terminal_rate_thrust_command.hpp`、`src/terminal_rate_thrust_command.cpp`、`test/terminal_rate_thrust_command_test.cpp`；`8716a9930ea1ac7dd9e1d8158a8dbf18da1e6ef9` | 有限性、协议域、原始 source/creation 时间与来源标签 | affine 推力映射、clamp/projection 或可发布命令载荷 |
| `docs/results/TERMINAL_PX4_SOURCE_AUDIT.md`；`a84359e806b4f894486a49df1d51c2ab7eb741f3` | 控制入口、时钟、内部 producer/consumer 审计依据，现场再次核对关键源码/哈希 | 运行时已验证推论 |
| `docs/results/Q0_RUNTIME_INTERFACE_AUDIT.md`；`d3789b5184683a89bdc08100c8cc79146592d2ca` | 请求/反馈/采用分离及未资格化边界 | 阶段通过声明 |
| `docs/plans/Q0_RUNTIME_CONTROL_OWNERSHIP_CONTRACT.md`；`d46e0e2ba925fb194d43f1fce10fed8989170d11` | 所有权与退出前置要求 | 原阶段代号命名的公开 API |
| `docs/plans/TERMINAL_RATE_THRUST_INTERFACE_QUALIFICATION_PLAN.md`；`08030c5434d03ec9ed5acfc04584206cb68f6b06` | 未来物理/运行时资格化依赖 | 激励、飞行或新控制接入 |

主目录只保留 `RuntimeControlOwnershipStateMachine` 一个 ownership 真源。参考语义已适配为八态、不同 requested/observed/result 类型、严格正时间与请求后反馈；不整分支合并或覆盖参考文档。

## 3. 固定本机控制链与旧输出来源

PX4 `/home/j/PX4-Autopilot`：`2ba5840a19ab00f92ce66ee5c09060745d3c6725`。历史 dirty 子模块为 flightgear_bridge、jsbsim_bridge、libmodal-json、NuttX/apps；未修改，不能称完整 checkout clean。

px4_msgs `/home/j/ws_sensor_combined/src/px4_msgs`：`f7d9fcb65e2cdf4cf556f658bde55682403dcc8c`，源码 clean。对应消息内容与 PX4 一致：

| 消息 | 版本 | SHA256 |
|---|---:|---|
| VehicleStatus | 4 | `35984922aa55b55caae393a907ecd1e42a31a2fb94c0cb09a0846d97d69d3e79` |
| VehicleControlMode | 0 | `7aefe90197d96024c4e4c5a9f71e5dba1ad9b6f6a16b272e81f81329bb012bcd` |
| VehicleRatesSetpoint | 0 | `ffd2818487ed90b95908a20b967a6ec4357a922aa59ca00919b01638f06a6c58` |
| OffboardControlMode | 未版本化消息 | `8bd6fa373300e5bd35ade9d34ba0e1f470b880bf5d5b2f5c9316957bbe2a40e7` |

production `src/aruco_precision_landing_cpp/src/px4_aruco_landing_node.cpp` 的核对位置：

- `1660–1700`：VehicleStatus subscription，OffboardControlMode/TrajectorySetpoint/VehicleCommand publishers；没有 VehicleControlMode 或 ACK subscription，也没有 rates/thrust/torque publisher。
- `2352–2357`：VehicleStatus 缓存；`2565–2607`：DO_SET_MODE/arm 请求与 observed nav_state/arming_state 分开，但不能据此证明 body-rate 层级。
- `4797–4810`：OffboardControlMode 固定 position=true、body_rate=false；`4811–4844`：TrajectorySetpoint 的位置/速度/加速度前馈；`4846–4873`：VehicleCommand。timestamp 来自 ROS node clock 的 ns/1000，本轮未验证与 Agent/PX4 时钟匹配。
- `3827–3850`：原 ABORT 清估计/窗口历史并生成当前 xy、abort_hover_alt 的 position target。这不是已经独立资格化的 terminal recovery source；本轮既未执行也未修改。

PX4 核对位置：`ModeUtil/control_mode.cpp:125–160` position 启用完整外环和 rate/allocation，body_rate 只保留 rate/allocation；多个 true flags 不是混合控制。`mc_pos_control/MulticopterPositionControl.cpp:612–615` 产生 attitude reference；`mc_att_control/mc_att_control_main.cpp:293,313–321,361–368` 在 attitude loop 下消费 q_d/thrust 并发布 rates/thrust。`mc_rate_control/MulticopterRateControl.cpp:181–185` 缓存 rate/thrust，无独立 command-creation-age watchdog；`offboardCheck.cpp:49–54` 的 COM_OF_LOSS_T 检查的是 heartbeat。

旧输出应来自下游 `vehicle_rates_setpoint` 的 normalized thrust/FRD rates；旧姿态应来自独立 `vehicle_attitude_setpoint.q_d` reference，而非 VehicleOdometry 测量姿态。当前 `uxrce_dds_client/dds_topics.yaml:67,71,90` 有 control_mode/ACK/status 输出；`:171,177,189,192` 的低层 setpoints 只有输入，没有所需旧下游 setpoint 输出与实际 adoption 证据。**这些来源仍是运行时阻塞项**。禁止将 TrajectorySetpoint 的 p/a、默认 0 或配置 hover 值当作旧 normalized/rate 输出。

`Tools/msg/templates/ucdr/msg.h.em:138–169` 及 uXRCE client 的 offset 转换没有证明原 source/creation/receive/adoption 已对齐；零值被替换、未来值被截断也不是原始时间正确的证明。VehicleCommandAck 没有本地 generation 字段，body-rate 层级变化也没有这里可假定的独立 ACK。库中的 request result 是本地 adapter 结果类型，不将 ACK、nav OFFBOARD、observed flags 和实际命令采用混同。

本次包构建使用现有安装的 px4_msgs 作为构建依赖；没有重新构建 PX4/消息，也没有证明运行中的 binary/typesupport/DDS participant 对应上述源码。所有 decoded feedback 测试都是合成快照。

## 4. 缺口、守卫与对应测试

实现位置相对 `src/aruco_precision_landing_cpp/`：`src/runtime_control_ownership_state_machine.cpp`，接口为同名 include header。

| 缺口/性质 | 实现位置 | 验证入口 |
|---|---|---|
| IDLE 越级、未 readiness、重复 request、ABORT/EXIT 自动重入 | start_approach / set_terminal_ready / request_handover / reset_session | 主测试 A/B/E/M；regression 的重复请求与非法 reset |
| 请求/结果误当模式确认、旧或等时反馈、错误 epoch/flags | decode_observed_px4_control_mode / post_request / observe_feedback / record_request_result | 主测试 C/D、Decoder；Additional 的版本/双来源年龄/flags/无 ACK 确认 |
| CONFIRMED 过早资格、缺旧锚点/姿态、非单位四元数、时间回放 | freeze_previous_command / qualify_first_command / qualify_next_command | 主测试 H/I/J、q/-q；regression 缺姿态、非单位 q、过期旧输出 |
| command 停更被 heartbeat 掩盖；confirmed/active 无输入超时 | advance / watchdog / evaluate | 主测试 E/F/G；Additional HeartbeatEventCannotReviveAlreadyExpiredCommand；ConfirmedWatchdogMustExpireWithoutFirstCommand |
| 模式/owner/独立来源失效或晚到拒绝不撤销资格 | fail / observe_feedback / record_request_result | 主测试 K/N；regression LateLocalRejectionAfterFeedbackRevokesQualification 等 |
| 恢复依赖求解器、恢复请求当成功、deadline 被刷新 | begin_recovery / acknowledge_recovery / reset_session / exit | 主测试 L/M；regression DuplicateRecoveryCannotExtendDeadline、LateRecoveryRejectionCancelsFeedbackConfirmation |
| **本次续执行发现并修复：非 active 状态或提前 timeout 返回保留过期 observed cache** | **watchdog:250 起，在所有分支前重新解码，原 source/receive time 不变** | **regression:108–143 四个新测试：ApproachTickExpiresObservedMode、AbortedTickExpiresObservedMode、ClosedTickExpiresObservedMode、HandoverTimeoutAlsoExpiresObservedMode** |

所有幅值、跳变、时效和 pairing 门显式提供并先检查配置合法性；fixture 中宽年龄只用于分离各门，不是飞行门限。姿态必须独立、同语义 REFERENCE_BODY_FRD_TO_NED；q/-q 等价，不把实际姿态和 reference 混比。没有 ROS publisher/node/timer 或动作回调；返回结构不含可发布 rate/thrust message。安全故障撤销资格，普通非法事件可同态拒绝并保留原因；不能把“拒绝了非法请求”泛化为“每个拒绝事件都必然 ABORT”。

## 5. 修复前与修复后实际证据

本次证据根（忽略目录）：

```text
/home/j/ws_aruco_landing/build/runtime_contract_20260918_resume1454/
```

| 本次实际执行 | GTest case | failures / errors / skipped | CTest targets | 结果 |
|---|---:|---|---:|---|
| standalone_before：继承实现重跑 | 66 | 0 / 0 / 0 | 1 | PASS，仅初始基线 |
| 新测试首次编译 | 未执行 | test exit 少传 reason 参数；编译失败不计行为复现 | 未执行 | 修正测试调用，未改实现 |
| standalone_reproduction：修改实现之前 | 70 | 4 / 0 / 0 | 1，失败 | 66 通过，4 个 observed expiry 断言失败 |
| standalone_final：修复后新构建 | 70 | 0 / 0 / 0 | 1，通过 | PASS |
| standalone_sanitized：ASan + UBSan | 70 | 0 / 0 / 0 | 1，通过 | PASS，无 sanitizer 诊断 |
| 新 colcon 包级离线回归 | 434，含上述 70 | 0 / 0 / 0 | 27，通过 | PASS |

本次续执行**新增 4 个 case**，继承 66 个；最终交付 70 个 ownership case。434 是包级 GTest case 的唯一计数，不应再加重复执行的 standalone case 当作不同测试。colcon 原始结果为 `461 tests, 0 errors, 0 failures, 0 skipped`，本环境为 434 GTest case + 27 CTest 包装结果，不是 461 个 GTest case。

修复前红色 XML：`standalone_reproduction/runtime_control_ownership_state_machine_test.xml`，SHA256 `4154b164d88fdecae514c309c0afe8f38925e4b0145e330daa39451658c6a7fb`；其 4 个失败均为可编译运行后的行为断言。baseline/green/sanitized 的同名 XML 和各目录 `Testing/Temporary/LastTest.log` 独立保存；包 XML 位于 `colcon_build/aruco_precision_landing_cpp/test_results/`，CTest Test.xml 位于相应 Testing 子目录。

旧目录 `build/runtime_contract_20260918_ownership_closure/` 的 `original.xml`（17/7 failures）、`reproduction.xml`（12/12 failures）、`late_event_reproduction.xml`（4/4 failures）及 before_implementation.tar 只在本次读取核对，未作为本次重新执行的证据。原 17 个旧测试混有 fixture 与行为问题，不能称为 7 个独立安全 bug。归档 SHA256 记录在新证据目录 `protection_supplement.md`。本次 fresh red→green 单独证明新发现的 cached-mode expiry 缺口。

## 6. 可复现构建与测试命令

从主目录执行。重新独立验收时替换证据目录名称，不覆盖本轮红/绿证据。

```bash
cmake -S src/aruco_precision_landing_cpp/test/runtime_control_ownership \
  -B build/runtime_contract_20260918_resume1454/standalone_final
cmake --build build/runtime_contract_20260918_resume1454/standalone_final -j2
ctest --test-dir build/runtime_contract_20260918_resume1454/standalone_final --output-on-failure

cmake -S src/aruco_precision_landing_cpp/test/runtime_control_ownership \
  -B build/runtime_contract_20260918_resume1454/standalone_sanitized \
  -DOWNERSHIP_ENABLE_SANITIZERS=ON
cmake --build build/runtime_contract_20260918_resume1454/standalone_sanitized -j2
ctest --test-dir build/runtime_contract_20260918_resume1454/standalone_sanitized --output-on-failure
```

`standalone_before` 与 `standalone_reproduction` 使用相同 CMake 入口，但分别在新增测试前、修改实现前执行。GCC 11.4 / GTest 1.11；standalone 使用 `-Wall -Wextra -Wpedantic -Werror`。包级命令实际为：

```bash
source /opt/ros/humble/setup.bash
export CMAKE_PREFIX_PATH=/home/j/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2:/home/j/ws_sensor_combined/install/px4_msgs:$CMAKE_PREFIX_PATH
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon --log-base build/runtime_contract_20260918_resume1454/colcon_build_log build \
  --base-paths src/aruco_precision_landing_cpp --packages-select aruco_precision_landing_cpp \
  --build-base build/runtime_contract_20260918_resume1454/colcon_build \
  --install-base build/runtime_contract_20260918_resume1454/colcon_install \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DOsqpEigen_DIR=/home/j/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2/lib/cmake/OsqpEigen \
  -Dosqp_DIR=/home/j/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2/lib/cmake/osqp \
  -Dpx4_msgs_DIR=/home/j/ws_sensor_combined/install/px4_msgs/share/px4_msgs/cmake

export LD_LIBRARY_PATH=/home/j/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2/lib:$LD_LIBRARY_PATH
ctest --test-dir build/runtime_contract_20260918_resume1454/colcon_build/aruco_precision_landing_cpp -N -R '_test$'
colcon --log-base build/runtime_contract_20260918_resume1454/colcon_test_log test \
  --base-paths src/aruco_precision_landing_cpp --packages-select aruco_precision_landing_cpp \
  --build-base build/runtime_contract_20260918_resume1454/colcon_build \
  --install-base build/runtime_contract_20260918_resume1454/colcon_install \
  --ctest-args -R '_test$' --output-on-failure
colcon test-result --test-result-base build/runtime_contract_20260918_resume1454/colcon_build --verbose
```

包构建为 `1 package finished`；stderr 中有未使用的 PYTHON_EXECUTABLE 和冻结 `terminal_contact_stabilization.cpp:186` 未使用形参告警，非本次 ownership 编译错误，不顺手改 baseline。包 test 同样为 `1 package finished`。

27 个 CTest target 是包内所有 `_test$` C++ GTest 入口；`time_source_guard_test` 仅构造 rclcpp::Time，无 Node/init/发布行为。构建虽编译现有 production executable，但没有运行它。未运行 `_tests` Python 实验入口、其他包、全仓实验、真实控制链和物理资格化；这是范围排除，不是声称那些测试已 PASS，也不混入 GTest skipped 计数。

## 7. 静态隔离、文件范围与保护

检查 package CMake、C++ test 入口和 ownership 类型，没有加入 ROS publisher/node/timer/动作回调；production node 没有 ownership 引用，基线 source/config/launch 没有本轮 diff。`git diff --check` 和 `git diff --cached --check` 均通过，包括历史 staged 内容检查；无须更改或取消暂存历史文件。

交付 allowlist（本报告与这些路径一起精确提交；不提交证据/build/install/log）：

```text
README.md
docs/guides/OPERATIONS.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/reference/SYSTEM_OVERVIEW.md
docs/reference/TERMINAL_NMPC_CONTROL_INTERFACE.md
docs/reference/RUNTIME_CONTROL_OWNERSHIP_CONTRACT.md
docs/results/RUNTIME_CONTROL_OWNERSHIP_VALIDATION.md
src/aruco_precision_landing_cpp/README.md
src/aruco_precision_landing_cpp/CMakeLists.txt
src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/runtime_control_ownership_state_machine.hpp
src/aruco_precision_landing_cpp/src/runtime_control_ownership_state_machine.cpp
src/aruco_precision_landing_cpp/test/runtime_control_ownership/CMakeLists.txt
src/aruco_precision_landing_cpp/test/runtime_control_ownership_regression_test.cpp
src/aruco_precision_landing_cpp/test/runtime_control_ownership_state_machine_test.cpp
src/aruco_precision_landing_cpp/test/runtime_control_ownership_test_fixture.hpp
```

保护记录为新证据目录 `protection_before.md` 和 `protection_supplement.md`。以下无关路径明确不属于 allowlist：

- 已暂存的 HIGH_SPEED_CONSTANT_VELOCITY_RELATIVE_MPC_BENCHMARK_PLAN.md，保留 index entry `100644 02efd60e30bb370f2637bcc89626634c3da2793b 0`；
- 已修改的 scripts/plot_typical_moving_deck_landing_trajectory.py；
- 已未跟踪的 FINAL_THESIS_RESEARCH_TARGET.md 与 PROCHAZKA_2024_MPC_FAA_BENCHMARK.md。

使用显式路径 add 与 `git commit --only -- <allowlist>`，不提交整个 index，不 push。提交前检查 hooks，提交后核对提交内容、四项无关内容 SHA256、历史 staged mode/blob/stage、参考 tracked/index/status 及历史产物内容/链接元数据摘要。实际提交 hash 与提交后结果记录在交付回复及忽略的 `build/runtime_contract_20260918_resume1454/postcommit_verification.md`，不把预提交检查写成已经发生的 post-commit 结果。

## 8. 下一阶段（本轮不执行）

单一建议：准备真实接口证据清单与无控制权的 source/timestamp/owner qualification 设计。先闭合实际 executable/typesupport/Agent 版本、旧输出与 reference 来源、实际唯一 owner、请求后反馈、首命令/缓存空窗与独立 position recovery；在这些前置项和另行授权齐备之前，不执行 Q1 或任何 terminal rate/thrust takeover。长期 contact-state、uncertainty calibration 与 NMPC 任务保持原独立阶段，不在本轮扩展。
