# 原请求 nominal 全步的离线构建与验收

2026-10-12，实现前登记。依赖沿 Terminal NMPC 现有系统 C++17/Eigen/GTest/Python3/NumPy 和 pinned acados v0.4.0、原 generated landing OCP；不安装或升级依赖。

数据流为封存六失败 request/前序 actual → fixture → 原 candidate/solver（只目标 nominal 全步）→ 原 rollout/reservation/coverage → 独立 Python 数学复核。模块落点为 terminal_nmpc_solver、contact_terminal_candidate；默认 false 的新参数是离线调用参数，不改节点/YAML/原库/codegen。源 fixture 从已有封存 `FROZEN_COMMON_CASES` 生成，SHA/原输出保持。模块不消费 evaluator 或外部候选。

在空目录执行：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_nominal_step_offline \
  -B /tmp/contact_nominal_step_release \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DFROZEN_COMMON_CASES="$FROZEN_COMMON_CASES" \
  -DACADOS_PREFIX="$ACADOS_PREFIX" -DTERMINAL_LANDING_DIR="$TERMINAL_LANDING_DIR"
cmake --build /tmp/contact_nominal_step_release --target contact_nominal_step_test -j2
ctest --test-dir /tmp/contact_nominal_step_release -R '^contact_nominal_step' --output-on-failure
```

`FROZEN_COMMON_CASES` 指向 validated-refinement RUN 原 common cases（不存在时按 archive_manifest 提取到新目录）；`ACADOS_PREFIX` 和 `TERMINAL_LANDING_DIR` 使用 Terminal NMPC 指南原 pinned 产物。RUN 的 configure.result.json 保存本次完整实参，不依赖新全局库。

成功标准：六原目标 request 和前序请求字节一致；新目标实际 raw0、KKT≤1e-7、原动态/四元数/path39/terminal42/下界及 robust coverage 全门通过；目标 candidate API≤50ms；非法输入/失败/reset 清 history、默认调用恢复 MERIT。独立重放不调用 tested solver，原动态≤1e-8/数学门保持。失败如实保留，不按 raw0 或编译成功称完成。

随后主任务显式设置默认 OFF 的 CONTACT_COMMON_FIXED_STEP_NOMINAL，原 48 共同输入/执行模型/完整计时门不变，保存实际控制轨迹/所有拒绝/FAIL/完整统计并独立重放。原 solver22、validated refinement、delayed-history/window/related 和安全包回归按主任务统一执行。所有命令/环境/退出码/日志/源码/依赖 SHA 保存在独立 RUN；无 stage/commit/push、ROS/PX4/Gazebo/真实飞行。
