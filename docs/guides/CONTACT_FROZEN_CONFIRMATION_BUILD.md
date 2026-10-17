# 冻结确认历史离线复现

先读[合同](../reference/CONTACT_FROZEN_CONFIRMATION.md)及[结果/限制](../results/CONTACT_FROZEN_CONFIRMATION_VALIDATION.md)。沿用[原构建前提](CONTACT_HELD_PREDICTION_COLD_RESERVATION_BUILD.md)：C++17/GCC11、Eigen/GTest、acados v0.4.0 commit `43354449192aa51557abda37d1bc17d907077354`、原三个生成目标库、Python标准库/NumPy/PyYAML及原PX4/native冻结源，无新依赖或重新codegen。所有输入均为显式离线；不启动ROS/PX4/Gazebo。

本轮RUN为 `build/contact_frozen_confirmation_20261015`，物理目录 `/var/tmp/contact_frozen_confirmation_run_20261015`。不能覆盖该RUN、原RUN或任何FAIL。新复现须先按两个证据索引核对archive/member SHA，在新目录恢复必要原request/result/common source和事件。恢复保持 `frozen_v2/<arm>` 与其父级manifest布局；新header generator逐SHA读取请求，已存在header仅在完整内容一致时复用。

完整argv、环境及退出码均在RUN的 `<label>.command.json/.exit.json/.log`，特别是：

- `before_*_configure/build/actual`：未改源码及123原请求基准；原tick272实际FAIL。
- `donor_*_configure`、`donor_final_build_*`、`final_wrapper_build_tracking`、`donor_boundary_build_v3`：最终当前代码独立Release构建与原目标库。
- `exact_*_actual`：最终冻结binary再验；执行前SHA见exact_binary_before_execution.json；与首次修复非耗时逐值同见exact_result_identity.json。
- `common_configure/common_donor_build/common_donor_actual`：原600 source的单项完整任务；与原原始失败输入字节一致。
- `donor_*_reference_v2/v3`、`donor_*_lower_reference`、`common_independent/common_period_focus`：独立数学、actual donor/lower、连续执行和完整计时。
- `guard_prefix_actual`、`related_actual`、`package_required_*`：原数值门、相关回归和审计后的纯C++包构建/test/test-result。

从项目根使用新空目录配置fixture；下面变量均须指向已核SHA的恢复物，不得指向改过的旧输入：

```sh
cmake -S src/aruco_precision_landing_cpp/test/contact_frozen_history_offline \
  -B "$CONTACT_BUILD" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DACADOS_PREFIX="$CONTACT_ACADOS" \
  -DTERMINAL_LANDING_DIR="$CONTACT_GENERATED" \
  -DFROZEN_HISTORY_REQUESTS="$CONTACT_FROZEN"
cmake --build "$CONTACT_BUILD" --target contact_frozen_history_test -j2
ctest --test-dir "$CONTACT_BUILD" -R '^contact_frozen_history_test$' \
  --output-on-failure --no-tests=error
ctest --test-dir "$CONTACT_BUILD" -R '^contact_frozen_reservation_boundary_test$' \
  --output-on-failure --no-tests=error
python3 src/aruco_precision_landing_cpp/test/contact_frozen_history_offline/test_frozen_history_reference.py \
  --frozen "$CONTACT_FROZEN" --build "$CONTACT_BUILD" --output "$CONTACT_REFERENCE"
```

IMPACT冻结cohort为2份271→272，TRACKING为121份；fixture必须携带原前缀而非仅末请求。最终TRACKING读者严格期望5 raw4+20 raw0仍失败，并要求原负gap276有真实witness。这些计数是该已见输入的回归合同，不是安全率。

共同任务复用原common配置的全部显式选项，只选择新增 `contact_frozen_confirmation_cycle_test`，输出在frozen_confirmation_cases；独立读者添加 `--frozen-confirmation --command-boundary --slew-recovery --general-opportunities`，保留完整600×201 source/297周期与所有实际命令。20端点/两次预算、50ms和真实停止条件不改。计时期间不并行编译/压缩/其他实验；完整上游计时仍未完成。

本轮在空Release/隔离colcon目录实际构建，没有复用旧对象；明确复用的生成库及acados/native依赖均记录SHA，runtime_libraries和generated_models随metadata封存。源码、命令和全部FAIL恢复后再复现。磁盘分区必须用工作目录实际路径检查；/home和/var/tmp不是同一文件系统。只在自身副本封存并实际恢复核SHA后回收自身重复输出，不清理旧FAIL、冻结baseline或其他人的数据。
