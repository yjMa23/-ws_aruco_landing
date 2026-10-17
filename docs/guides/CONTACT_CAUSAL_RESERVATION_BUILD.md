# 固定入口预留与原 N1 复现

仅ROS-free离线。先读[理论合同](../reference/CONTACT_CAUSAL_RESERVATION.md)、[结果](../results/CONTACT_CAUSAL_RESERVATION_VALIDATION.md)及[证据索引](../results/CONTACT_CAUSAL_RESERVATION_EVIDENCE_INDEX.json)，按索引实际恢复核SHA，再运行。原输入/previous/source和所有旧FAIL只读；使用新空输出目录，禁止覆盖既有结果。不运行ROS/SITL/在线/实机，不stage/commit/push。

依赖版本、来源及安装遵循[冻结确认构建](CONTACT_FROZEN_CONFIRMATION_BUILD.md)：C++17/GCC11、CMake3.22、Eigen3.4/GTest1.11、Python3.10及NumPy/PyYAML，原acados v0.4.0 commit `43354449192aa51557abda37d1bc17d907077354`，原FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY生成模型。无新依赖、重新codegen、参数变更或ROS运行时。依赖须先按该指南准备，不能仅复制新binary便声称可重建。

在仓库根，`CASE_BUILD`必须是新空目录，`HISTORY`为按前轮索引恢复的原`frozen_v2/tracking_only`（121）或`impact_capture_only`（2），`GENERATED`为同臂原generated目录。两个臂分别构建，不混用链接库。

```bash
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
cmake -S src/aruco_precision_landing_cpp/test/contact_frozen_history_offline \
  -B "$CASE_BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPACKAGE_ROOT="$PWD/src/aruco_precision_landing_cpp" \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$PX4_SOURCE" \
  -DCMAKE_PREFIX_PATH="$OSQP_EIGEN_PREFIX" -DACADOS_PREFIX="$ACADOS_PREFIX" \
  -DTERMINAL_LANDING_DIR="$GENERATED" -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DFROZEN_HISTORY_REQUESTS="$HISTORY"
cmake --build "$CASE_BUILD" --target contact_frozen_history_test -j2
ctest --test-dir "$CASE_BUILD" -R '^contact_frozen_history_test$' --output-on-failure --no-tests=error
python3 src/aruco_precision_landing_cpp/test/contact_frozen_history_offline/test_frozen_history_reference.py \
  --frozen "$HISTORY" --build "$CASE_BUILD" --output "$REFERENCE_OUTPUT"
```

TRACKING单独运行新已注册用例，工作目录`causality_contract_cases`与有序历史隔离：

```bash
ctest --test-dir "$CASE_BUILD" -R '^contact_frozen_reservation_causality_test$' \
  --output-on-failure --no-tests=error
```

本轮精确命令以RUN的`after_tracking_only_configure.command.json`、`validated_impact_capture_only_configure.command.json`、`validated_*_build.command.json`、`after_*_actual.command.json`和`after_*_reference.command.json`为准。最初TRACKING配置时部分线程环境变量未设，实际测试均显式单线程；记录未被改写。新CMake注册后只重新配置、不改变两个实际binary，其SHA前后比较另存。

相关回归复用原`contact_recovery_scenes_offline`入口，在新Release目录指定原FULL生成库及原`FROZEN_RECOVERY_CASES`/`FROZEN_TRANSLATION_CASES`。完整选定16测试名、配置、构建和独立读者由RUN `recovery_configure/build`、`related_actual.command.json`记录；不能运行全部历史负测试后把原故意FAIL当新回归错误。三variant公式实际/独立检查由`variant_formula_*`记录，`formula_reference.py`明确期望零controller记录、三公式样本。

验收要求原request/actual previous字节不变、四N1首轮采用原相邻历史而非fresh cold、下一同请求收紧raw0且完整Bound/coverage，所有提交lower非减，原39/42/strict gap/动力学/KKT/50ms不动。独立读者输出100 Bound+21保留拒绝；测试进程exit0不表示21拒绝被修复。保存完整argv、配置/环境、退出码、日志、源码/对象/依赖/运行库SHA，封存并实际恢复重读核SHA。完整共同矩阵、未见测试、含上游计时和真实命令接触评价需要各自重新验收。

存储映射：前轮ENOSPC片段的原SHA保留在新索引中，当前由完整before_tracking_only档案的精确前缀表示。核旧索引前，运行新RUN的`restore_prior_partial.py <完整档案> <新空恢复文件>`，它先核完整档案SHA，再写入/fsync/重读核原片段SHA；实际命令与两份恢复证明已封存。不能把该片段当有效tar或删掉FAIL分类。当前大payload恢复是逐成员有界，非全部同时落盘。

新runtime是两个持久分卷：先逐卷核SHA，按索引顺序连接，核整体SHA `ee655bdb7e8c0b2ef78c5a61b87a4d4fc6991caa560d543ea4d96ae6f90b2606` 后按manifest恢复。`persist_and_restore.py`记录本次从持久卷实际有界恢复的方法，重跑应使用新空目标且不得覆盖原卷。前两轮自身源码/派生CSV/元数据副本的恢复映射亦见新索引；归档成员路径和SHA由各自reclamation收据逐项给出。
