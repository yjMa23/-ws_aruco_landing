# 共同约束目标对照构建与重放

仅ROS-free离线。先读[理论和I/O合同](../reference/TERMINAL_COMMON_CONSTRAINT_OBJECTIVES.md)、[实际报告](../results/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_VALIDATION.md)、AGENTS及[证据索引](../results/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_EVIDENCE_INDEX.json)。旧消融及其FAIL不覆盖；不stage/commit/push，不运行SITL、online、真实动态接触、正式采集或实机入口。

工具链沿用GCC11/CMake3.22/C++17、Eigen3/GTest、Python3/NumPy/PyYAML，固定CasADi3.6.7、acados v0.4.0 commit43354449192aa51557abda37d1bc17d907077354、tera renderer0.0.34。构建环境及依赖安装沿用TERMINAL_NMPC_READINESS和CONTACT_THRUST_SLEW_CAPTURE_BUILD；本模块不升级依赖。实际完整argv/env和返回码在RUN `*.command.json`、`generation_environment.json`、`*.exit.json`，不能凭一条成功日志推断可复现。

从项目根目录开始，恢复索引中的冻结输入和旧库（同SHA），设task变量，不复用旧输出目录：

```bash
task_repo="$PWD"
task_acados="$task_repo/build/terminal_nmpc_readiness_20260918/deps/acados"
task_python="$task_repo/build/terminal_nmpc_readiness_20260918/venv/bin/python"
task_run="$task_repo/build/contact_common_objective_reproduction"
task_model="$task_run/model"
task_build="$task_run/replay"
mkdir -p "$task_run"
export TMPDIR=/dev/shm PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export ACADOS_SOURCE_DIR="$task_acados"
export LD_LIBRARY_PATH="$task_acados/lib"
export TERA_PATH="$task_repo/build/terminal_nmpc_readiness_20260918/deps/tera_renderer/target/release/t_renderer"
"$task_python" scripts/generate_terminal_impact_ablation_ocp.py \
  --config src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json \
  --acados-source "$task_acados" --variant TRACKING_ONLY \
  --common-terminal-constraints --output "$task_model"
"$task_python" src/aruco_precision_landing_cpp/test/terminal_impact_ablation_offline/qualify_impact_ablation.py \
  --config src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json \
  --frozen build/terminal_nmpc_full_duration_20261011/full_duration \
  --landing "$task_model" --common-terminal-constraints --output "$task_run/preflight.json"
cmake -S src/aruco_precision_landing_cpp/test/contact_common_objective_offline -B "$task_build" \
  -DPACKAGE_ROOT="$task_repo/src/aruco_precision_landing_cpp" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$HOME/PX4-Autopilot" \
  -DCMAKE_PREFIX_PATH="$HOME/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2" \
  -DCONTACT_CANDIDATE_RESERVATION=ON -DACADOS_PREFIX="$task_acados" \
  -DTERMINAL_LANDING_DIR="$task_model" -DCOMMON_CONSTRAINT_PREFLIGHT="$task_run/preflight.json" \
  -DFROZEN_HISTORY_REQUESTS="$task_repo/build/contact_frozen_confirmation_20261015/frozen_v2/tracking_only"
cmake --build "$task_build" --target contact_common_objective_test -j2
ctest --test-dir "$task_build" --output-on-failure -R '^contact_common_objective_ordered_test$'
python3 src/aruco_precision_landing_cpp/test/contact_common_objective_offline/test_common_objective_reference.py \
  --frozen build/contact_frozen_confirmation_20261015/frozen_v2/tracking_only \
  --build "$task_build" --output "$task_run/independent.json"
```

PX4_SOURCE需填写已有PX4 checkout的实际路径；上述命令与本机实际目录相同。实际构建及依赖目录精确值在corrected_replay_configure_actual.command.json，使用者须显式提供自己的目录。安装源/固定版本沿用原依赖构建文档，不能从全局碰巧存在的acados加载。FULL/IMPACT复用旧库也须分别运行共同约束72点预检；它们不是已完成的新三臂完整执行矩阵。

相关9 targets的精确构建清单见related_build_actual.command.json，12 CTest及独立新输出映射见clean_regression_mapping.json；首次ENOSPC输出不覆盖。预检common标志为false或库SHA不符时，CMake必须在新binary构建前拒绝。全部原121请求逐字节/actual previous相同、前100正例保留、1原N6必要排除独立成立、所有Bound原门和50ms成立；其余失败完整报告。该测试返回0表示记录完整及这些断言成立，不表示4项数值失败或全部请求deadline已解决；全部耗时另用evaluation完整统计。

存储建议预留至少2GB持久空间及足够临时输出空间；本机曾在临时空间耗尽时产生保留的FAIL。封存脚本seal_runtime.py生成逐成员manifest、压缩到预备位置、写入/fsync持久档案、重读SHA，再从持久档案逐成员实际恢复核SHA。metadata还需独立封存实际恢复；没有恢复凭证不能回收副本。所有source/cache映射见索引，完整档案不随Git提交。
