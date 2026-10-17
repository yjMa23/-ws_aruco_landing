# 逐步必要捕获界构建与重放

仅ROS-free离线，不运行SITL、online、动态真实接触、正式采集或实机入口，不stage/commit/push。先读AGENTS、[理论/I/O与误差外扩](../reference/CONTACT_STAGEWISE_CAPTURE_REACHABILITY.md)、[实际报告](../results/CONTACT_STAGEWISE_CAPTURE_VALIDATION.md)和[证据索引](../results/CONTACT_STAGEWISE_CAPTURE_EVIDENCE_INDEX.json)。

沿用CONTACT_COMMON_CONSTRAINT_OBJECTIVES_BUILD的固定GCC11/CMake3.22/C++17、Eigen/GTest/NumPy/PyYAML、CasADi3.6.7、acados commit43354449192aa51557abda37d1bc17d907077354；不升级依赖、不重新codegen。先从前轮索引恢复同SHA原121请求、共同约束TRACKING库与其72点preflight。下面从项目根目录运行，输出必须新空目录，依赖来源/安装和模型构建沿用前篇；实际完整argv/env保存在RUN的command.json，不能以碰巧加载全局库代替。

```bash
task_repo="$PWD"
task_run="$task_repo/build/contact_stagewise_reproduction"
task_build="$task_run/replay"
task_acados="$task_repo/build/terminal_nmpc_readiness_20260918/deps/acados"
# 显式填写已恢复并核SHA的库和preflight，不对旧消融库自报共同约束资格。
task_model=/dev/shm/contact_common_constraint_objectives_20261015/TRACKING_ONLY/generated
task_preflight="$task_repo/build/contact_terminal_constraint_consistency_20261015/bound_tracking_only_preflight.json"
mkdir -p "$task_run"
export TMPDIR=/dev/shm PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export LD_LIBRARY_PATH="$task_acados/lib"
cmake -S src/aruco_precision_landing_cpp/test/contact_common_objective_offline -B "$task_build" \
  -DPACKAGE_ROOT="$task_repo/src/aruco_precision_landing_cpp" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$HOME/PX4-Autopilot" \
  -DCMAKE_PREFIX_PATH="$HOME/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2" \
  -DCONTACT_CANDIDATE_RESERVATION=ON -DACADOS_PREFIX="$task_acados" \
  -DTERMINAL_LANDING_DIR="$task_model" -DCOMMON_CONSTRAINT_PREFLIGHT="$task_preflight" \
  -DFROZEN_HISTORY_REQUESTS="$task_repo/build/contact_frozen_confirmation_20261015/frozen_v2/tracking_only"
cmake --build "$task_build" --target contact_common_objective_test contact_frozen_history_test -j2
ctest --test-dir "$task_build" --output-on-failure -R '^contact_common_objective_ordered_test$'
python3 src/aruco_precision_landing_cpp/test/contact_common_objective_offline/test_common_objective_reference.py \
  --frozen build/contact_frozen_confirmation_20261015/frozen_v2/tracking_only \
  --build "$task_build" --output "$task_run/independent_trajectories.json"
mkdir "$task_build/bound_cases"
(
  cd "$task_build/bound_cases"
  "$task_build/history/contact_frozen_history_test" \
    --gtest_filter=FrozenThrustSlewCapture.OriginalN6AndN7MustBeExcludedBeforeBackend:FrozenThrustSlewCapture.AllOriginalInputsAndExpandedBallsKeepConservativeBounds \
    --gtest_output="xml:$task_run/bounds.xml"
)
python3 src/aruco_precision_landing_cpp/test/contact_vertical_reachability_offline/test_stagewise_reference.py \
  --frozen build/contact_frozen_confirmation_20261015/frozen_v2/tracking_only \
  --bounds "$task_build/bound_cases/all_vertical_bounds.jsonl" --output "$task_run/independent_bounds.json"
```

PX4/osqp/acados路径需对应实际已安装checkout，原命令固定值在stagewise_configure_actual.command.json。新-S/-B隔离构建及有序重放先完成；理论界和caller后续仅两条历史排除断言同步，实际单独编译/link的新caller记录见caller_compile_actual.command.json及caller_link_actual.command.json，原core/common binary未改变。caller_bounds_actual及final_repository_stagewise_reference_actual完成最终源码的2 GTest/121界与独立复核；旧source/binary/早期结果不覆盖，最终对象来源在compiled provenance中分列。

9相关targets构建及12 CTest的精确命令见stagewise_related_build_actual.command.json和stagewise_related_regressions_actual.command.json。旧完整FrozenActualHistory属于旧inner消融协议，不与新cost-only实验混为一个执行矩阵；不要不加filter运行所有历史实验。

验收要求：121请求字节/actual previous保持、前116 Bound逐项保留；仅独立正分离允许0backend必要排除；全部实际/失败/API/solver/backend尝试耗时保存。当前实际仍有3数值失败/1完整API超时，不以CTest返回0称所有请求通过。模型preflight/library SHA不匹配时原CMake须拒绝。

完整数据/全部FAIL必须封存后从持久档案实际恢复写入/fsync/读SHA，再回收自身重复输出。metadata与三个runtime档案分别核验，caller archive和未采用初值档案不充当实际完整队列。旧RAM restore scratch与prepared副本已按新索引映射回收，原frozen cache链接目标仍保留。建议持久及临时空间各≥2GB；原空间失败、脚本失败和更正记录保留。
