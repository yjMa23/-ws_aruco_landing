# 原消融19目标的全步复现与共同执行

2026-10-12，实现前登记。不重生成/安装库，直接只读复用上一消融三个已资格库；依赖保持C++17/Eigen/GTest、原NumPy/Python及pinned acados、原curvature guard。原generator/config/default入口不变。

在全新外部目录构建专属target：

```bash
cmake -S src/aruco_precision_landing_cpp/test/terminal_impact_ablation_offline \
  -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE="$PYTHON" -DACADOS_PREFIX="$ACADOS_PREFIX" \
  -DTERMINAL_LANDING_DIR="$FROZEN_ABLATION_ROOT/$VARIANT/generated" \
  -DFROZEN_FULL_DURATION="$FROZEN_FULL_DURATION" \
  -DFROZEN_ABLATION_ROOT="$FROZEN_ABLATION_ROOT"
cmake --build "$BUILD" --target terminal_ablation_nominal_step_test -j2
ctest --test-dir "$BUILD" -R '^terminal_ablation_nominal_step' --output-on-failure
```

`FROZEN_ABLATION_ROOT`是上轮含FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY的只读qualified目录（release_final/cases固定原目标），`VARIANT`按三臂各独立process/目录；`FROZEN_FULL_DURATION`仍原六scene输入。Python/ACADOS_SOURCE_DIR/LD_LIBRARY_PATH/固定TERA_PATH及单线程环境沿上一消融指南，实际完整实参另存新RUN。新target未设置FROZEN_ABLATION_ROOT时不启用，旧入口行为保持。

fixture独立读取原actual result选择raw2或reported elapsed>.05的固定19目标，保存request SHA，前序逐个真实MERIT求解；目标MERIT与FIXED对照。原源码/库/参数/100iter/所有门只读。只在实际求解后保存result/snapshot/wall，无外部候选或plant副作用。独立Python重算所有真实raw0的KKT、动力学、记忆、39/42、成本及curvature，重验原输入/首初值和失败清history/默认恢复。原九raw2以及新的失败输出都保留。

通过模块后，主任务用共同runner分别链接三个同名库（独立process），统一显式CONTACT_COMMON_FIXED_STEP_NOMINAL；保持原共同source/5m初态/owner/native/物理/50ms完整采用门及独立重放。模块wall不替代完整controller/owner/native/深复制计时。共享runner/总览/计划由主任务同步。本RUN记录argv/env/exit/log/源码/依赖/数据SHA与小证据；raw/build在/var/tmp，归档只收新必要数据和binary/源码快照，不复制旧大库目录。无stage/commit/push及任何真实运行。
