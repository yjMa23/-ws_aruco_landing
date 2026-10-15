# Terminal NMPC 数学依赖与 C/C++ 求解工具链构建

更新：2026-10-10。§1–§4 保留 2026-09-18 的数学/工具链准入构建背景；已有固定依赖只读复用，不重新安装或覆盖。当前真实landing OCP、原固定请求正常策略重放、完整stationarity/曲率诊断与standalone验收命令见 **§7**，包级安全C++回归见§5。当前新证据目录为 `build/terminal_nmpc_stationarity_20261010/`；旧resume目录仅作历史输入，不重复覆盖。当前结果/错误/分层计数见 [closed-loop validation](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)，历史准入见 [readiness report](../results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md)。模型与输入布局见 [problem formulation](../reference/TERMINAL_NMPC_PROBLEM_FORMULATION.md)。所有命令只运行离线求解/测试，不启动 ROS node、PX4 或 Gazebo。

## 1. 数据流与构建落点

```text
explicit synthetic config + C++ Eigen reference
       ├─ contact core / nominal model GTest
       └─ CasADi expressions -> generated C math/Jacobian
                                -> C++ same-input + finite-difference executable
scalar nonlinear OCP -> acados generated C solver -> C++ real-solve smoke
```

历史固定 venv/依赖位于主目录忽略的 `build/terminal_nmpc_readiness_20260918/`。该目录现在仅作 DEPS，不作为重验输出；重验必须生成新 ignored RUN，不覆盖旧 generated/build/install/log，不改 `.bashrc` 或系统依赖。以下历史安装示例仅用于全新依赖环境，已有环境直接使用 §7；shell 变量需要在每个新 shell 重新设置。

```bash
export ROOT="$PWD"
export RUN="$ROOT/build/terminal_nmpc_readiness_20260918"
export ACADOS_SOURCE_DIR="$RUN/deps/acados"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

源码落点：包 include/src 下 `contact_relative_state`、`terminal_nominal_model`；独立 CMake 位于 `src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/`；生成器位于 scripts，开发参数 JSON 位于包 config。旧 DeckPlaneGeometry 仅作为 frozen geometry dependency，不改其 off-plane 诊断数学。

## 2. 工具与固定依赖

本机已检查 Python 3.10.12、CMake、GCC/G++；系统当前 Python 没有 casadi/acados_template，不代表所有环境都没有。构建需要 Eigen3、GTest、Threads、C/C++17 编译器、Git、Make、Python venv。C++ standalone 不需要 source ROS。

唯一后端：acados v0.4.0 / commit `43354449192aa51557abda37d1bc17d907077354`，CasADi3.6.7。实际 Python 直接/传递版本写入 `scripts/terminal_nmpc_requirements.lock`；acados 子模块 commit、renderer hash 和生成器 provenance 另记录在结果中。新环境必须按 lock 安装，不让 pip 任意选择后续版本。

隔离安装，不 sudo、不升级系统/ROS、不覆盖既有 OSQP/OsqpEigen：

```bash
python3 -m venv "$RUN/venv"
"$RUN/venv/bin/python" -m pip install pip==24.3.1 setuptools==75.3.0 wheel==0.45.1
"$RUN/venv/bin/python" -m pip install -r scripts/terminal_nmpc_requirements.lock

git clone --depth 1 --branch v0.4.0 https://github.com/acados/acados.git "$ACADOS_SOURCE_DIR"
git -C "$ACADOS_SOURCE_DIR" rev-parse HEAD
git -C "$ACADOS_SOURCE_DIR" submodule update --init --depth 1 external/blasfeo external/hpipm
cmake -S "$ACADOS_SOURCE_DIR" -B "$RUN/acados_build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$ACADOS_SOURCE_DIR" \
  -DBLASFEO_TARGET=GENERIC -DHPIPM_TARGET=GENERIC -DACADOS_WITH_QPOASES=OFF
cmake --build "$RUN/acados_build" -j2
cmake --install "$RUN/acados_build"
"$RUN/venv/bin/python" -m pip install --no-deps --no-build-isolation -e "$ACADOS_SOURCE_DIR/interfaces/acados_template"
```

模板 renderer 固定为 acados v0.4.0 所要求的 `tera_renderer v0.0.34`。本次 GitHub release 二进制直链在当前环境读取超时，因此没有把自动下载超时写成 PASS；改为在 ignored readiness build 目录内从官方 `acados/tera_renderer` tag `v0.0.34`（commit `c41c5a03a03a42d3ac5084ddcd415502f7721b05`）构建 renderer，并通过 `TERA_PATH` 显式传给 acados codegen。该恢复路径不 sudo、不改系统 Rust/Cargo、不提交第三方依赖或 renderer。

官方说明：
https://docs.acados.org/python_interface/
https://docs.acados.org/c_interface/
https://web.casadi.org/docs/

浮动官网用于原理/API说明；本项目实际调用必须匹配固定版本源码。Python 只用于构造表达式/生成 C，不是 C++ smoke 求解时的 wrapper。

## 3. 核心生成与独立构建

预期接口命令（具体参数由本轮生成器同步实现）：

```bash
"$RUN/venv/bin/python" scripts/generate_terminal_nmpc_model.py \
  --config src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json \
  --output "$RUN/generated/math"
TERA_PATH="$RUN/deps/tera_renderer/target/release/t_renderer" \
ACADOS_SOURCE_DIR="$ACADOS_SOURCE_DIR" \
LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
"$RUN/venv/bin/python" scripts/generate_nonlinear_ocp_smoke.py \
  --config src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json \
  --acados-source "$ACADOS_SOURCE_DIR" \
  --output "$RUN/generated/acados_smoke"

cmake -S src/aruco_precision_landing_cpp/test/terminal_nmpc_offline \
  -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release \
  -DTERMINAL_GENERATED_DIR="$RUN/generated/math" \
  -DTERMINAL_SMOKE_DIR="$RUN/generated/acados_smoke" \
  -DACADOS_PREFIX="$ACADOS_SOURCE_DIR" \
  -DPython3_EXECUTABLE="$RUN/venv/bin/python"
cmake --build "$RUN/standalone" -j2
ctest --test-dir "$RUN/standalone" --output-on-failure
"$RUN/venv/bin/python" src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/test_symbolic_contract.py \
  --config src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json
```

独立 CMake 必须允许在工具链尚不可用时构建纯 C++ contact/model 数学测试；但没有生成 C/真实 solver 时 readiness 门不能 PASS。不能使用 mock solver、只检查 import 或跳过后宣称工具链通过。

生成预期产物：C 数学函数/header、dense Jacobian、配置/生成来源 manifest、acados C solver/header/模型导数 C 与共享库。所有在 ignored RUN；不把依赖或生成文件加进 Git。版本、配置和生成器修改后必须重新生成并验证。

## 4. 测试验收

- contact core：本主目录重新编译运行，覆盖 geometry/kinematics/timing/overflow；不继承 reference 历史 PASS。
- C++ model：hover T=mg、free fall、平移、纯转动、q/-q、RK4误差与norm、非零 G/B、参数/epoch/时间/有限性/来源/几何与 SO(3) 求解域。
- impact：正负 normal speed、tangent、惯量 lever arm、e=0/1、非法参数、原始/平滑误差界、tracking-only 与 impact-aware 固定样本。
- codegen：186输出与 C++同输入比较；186×70 Jacobian 对独立 C++ central differences，各块分别记录最大误差，门见理论文档。
- Python：symbolic layout、terminal 不依赖 u_N、控制记忆、解析 witness、time grid 与固定 acados 接口表达能力；不求解 landing OCP。
- C++ scalar OCP：真实 constrained nonlinear solve、KKT/defects/constraints、重复、warm/cold、非法输入、合法但互不相容约束；保留 raw status与独立 infeasibility 证据。记录 wall time，但不宣称目标 NMPC实时。

GTest case、CTest target、Python unittest case、重复运行必须分层计数，不把包装项或重复测试加成新的独立 case。未知实验 harness 先读源码，禁止运行会启动 flight/simulation/capture 的入口。

## 5. 受影响离线回归

ownership 独立入口：

```bash
cmake -S src/aruco_precision_landing_cpp/test/runtime_control_ownership \
  -B "$RUN/ownership_regression"
cmake --build "$RUN/ownership_regression" -j2
ctest --test-dir "$RUN/ownership_regression" --output-on-failure
```

包回归在全新目录构建。原 OSQP prefix、px4_msgs 安装只读作为已有构建依赖；不覆盖它们。明确选择已经检查为无节点运行的 `_test$` C++ targets，不运行 `_tests` 实验脚本。

```bash
source /opt/ros/humble/setup.bash
export MPC_PREFIX="$HOME/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2"
export CMAKE_PREFIX_PATH="$MPC_PREFIX:$HOME/ws_sensor_combined/install/px4_msgs:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$MPC_PREFIX/lib:$LD_LIBRARY_PATH"
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon --log-base "$RUN/colcon_build_log" build \
 --base-paths src/aruco_precision_landing_cpp --packages-select aruco_precision_landing_cpp \
 --build-base "$RUN/colcon_build" --install-base "$RUN/colcon_install" \
 --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
 -DPython3_EXECUTABLE=/usr/bin/python3 \
 -DOsqpEigen_DIR="$MPC_PREFIX/lib/cmake/OsqpEigen" \
 -Dosqp_DIR="$MPC_PREFIX/lib/cmake/osqp" \
 -Dpx4_msgs_DIR="$HOME/ws_sensor_combined/install/px4_msgs/share/px4_msgs/cmake"
ctest --test-dir "$RUN/colcon_build/aruco_precision_landing_cpp" -N -R '_test$'
colcon --log-base "$RUN/colcon_test_log" test \
 --base-paths src/aruco_precision_landing_cpp --packages-select aruco_precision_landing_cpp \
 --build-base "$RUN/colcon_build" --install-base "$RUN/colcon_install" \
 --ctest-args -R '_test$' --output-on-failure
colcon test-result --test-result-base "$RUN/colcon_build" --verbose
```

## 6. 提交与边界

> 以下提交条件为历史工作流记录；当前GN/EXACT独立资格化以§9和implementation plan §17为准：本轮无论结果均不stage/commit/push，默认GN不迁移。历史“下一任务”不覆盖NEXT_DEVELOPMENT_PLAN §10。

执行 `git diff --check`、`git diff --cached --check`；实际比较原始快照与结束时四项 protected 内容/hash/mode/index/status、scope 外逐文件内容/mode和index，检查新增 untracked。checker 退出码0不能替代比较。保持同一真实 checkout 和原 allowlist，不重设 baseline，也不扩大排除范围。

仅全部 necessary targeted/reference/affected regression 及 protection/diff 门 PASS 后，才精确暂存 allowlist，使用 `git commit --only -m "feat(nmpc): validate synthetic terminal closed loop" -- <实际路径>`，避免带入历史 staged HIGH_SPEED 文件。不提交生成物/依赖/日志，不 push。任何必要门 FAIL/NOT_RUN 则不创建完成提交；当前为 `TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED`，唯一下一任务为初始path39绑定缺口的独立修复与同输入资格化；原cycle-2收敛门仍红灯。不要同时修改Hessian配置，不重新实现NMPC、不进入SITL。

## 7. 当前 landing OCP + original exact-request 的完整复现

下面命令在本任务真实 checkout 中执行，复用只读固定依赖以及原始 lossless snapshot。每次输出均新建 ignored RUN。原 snapshot、exact 数学样本与 diagnostic iterate 是本任务已保存的输入，不从失败输出构造新初值；缺少它们须恢复原证据，不能默默重造一份较容易通过的请求。

```bash
set -eo pipefail
export ROOT="$(git rev-parse --show-toplevel)"
cd "$ROOT"
export DEPS="$ROOT/build/terminal_nmpc_readiness_20260918"
export ORIGINAL_BASE="$ROOT/build/terminal_nmpc_convergence_20261009_224234"
export SNAPSHOT="$ORIGINAL_BASE/rollpitch_cycle2.bin"
export RUN="$(mktemp -d "$ROOT/build/terminal_nmpc_stationarity_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export ACADOS_SOURCE_DIR="$DEPS/deps/acados"
export TERA_PATH="$DEPS/deps/tera_renderer/target/release/t_renderer"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export CFG="$ROOT/src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json"
export PY="$DEPS/venv/bin/python"
test -r "$SNAPSHOT"
test -r "$SNAPSHOT.json"
test -r "$ORIGINAL_BASE/exact_math_samples.hex"
test -r "$ORIGINAL_BASE/curvature/single_cold_failed_iterate.json"
test "$(git -C "$ACADOS_SOURCE_DIR" rev-parse HEAD)" = 43354449192aa51557abda37d1bc17d907077354
"$PY" -c 'import casadi; assert casadi.__version__ == "3.6.7"'
sha256sum "$SNAPSHOT" "$CFG"

"$PY" scripts/generate_terminal_nmpc_model.py \
  --config "$CFG" --output "$RUN/generated/math" \
  2>&1 | tee "$RUN/codegen_math.log"
"$PY" scripts/generate_terminal_landing_ocp.py \
  --config "$CFG" --acados-source "$ACADOS_SOURCE_DIR" \
  --output "$RUN/generated/landing" 2>&1 | tee "$RUN/codegen_landing.log"
"$PY" scripts/generate_nonlinear_ocp_smoke.py \
  --config "$CFG" --acados-source "$ACADOS_SOURCE_DIR" \
  --output "$RUN/generated/acados_smoke" 2>&1 | tee "$RUN/codegen_smoke.log"

cmake -S src/aruco_precision_landing_cpp/test/terminal_nmpc_offline \
  -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release \
  -DTERMINAL_GENERATED_DIR="$RUN/generated/math" \
  -DTERMINAL_SMOKE_DIR="$RUN/generated/acados_smoke" \
  -DTERMINAL_LANDING_DIR="$RUN/generated/landing" \
  -DACADOS_PREFIX="$ACADOS_SOURCE_DIR" \
  -DPython3_EXECUTABLE="$PY" \
  -DTERMINAL_REPLAY_SNAPSHOT="$SNAPSHOT" \
  -DTERMINAL_STATIONARITY_REPLAY="$RUN/replay" \
  -DTERMINAL_EXACT_MATH_SAMPLES="$ORIGINAL_BASE/exact_math_samples.hex" \
  -DTERMINAL_DIAGNOSTIC_ITERATE="$ORIGINAL_BASE/curvature/single_cold_failed_iterate.json" \
  2>&1 | tee "$RUN/configure.log"
cmake --build "$RUN/standalone" -j2 2>&1 | tee "$RUN/build.log"
sha256sum scripts/generate_terminal_landing_ocp.py \
  "$RUN/generated/landing/terminal_landing.json" \
  "$RUN/generated/landing/libacados_ocp_solver_terminal_landing.so" \
  | tee "$RUN/fingerprints.txt"

"$RUN/standalone/terminal_nmpc_replay" stationarity "$SNAPSHOT" "$RUN/replay" \
  2>&1 | tee "$RUN/replay.log"
# stationarity模式先执行原normal-policy前缀和target并落盘，再零次solve求末态导数。
# exit 0只表示诊断采集完成；必须读每个raw/candidate，不代表收敛。
# loaded_landing_library必须位于本RUN，prefix/initialization须与原snapshot逐位核对。
"$PY" src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/test_landing_contract.py \
  --config "$CFG" --snapshot "$SNAPSHOT.json" --landing "$RUN/generated/landing" \
  --stationarity-replay "$RUN/replay" --stationarity-output "$RUN/stationarity_report.json" \
  2>&1 | tee "$RUN/stationarity_analysis.log"
# report.json与同名npz保存完整KKT/各通道Hessian；已有输出不会覆盖。
set +e
ctest --test-dir "$RUN/standalone" --output-on-failure \
  --output-junit "$RUN/standalone_ctest.xml" 2>&1 | tee "$RUN/standalone_ctest.log"
STANDALONE_CTEST_RC=${PIPESTATUS[0]}
set -e
printf '%s\n' "$STANDALONE_CTEST_RC" | tee "$RUN/standalone_ctest.exit_code"
# 不在失败后退出整个验证流程：仍使用同一RUN执行§5的独立包级回归。
# 最终提交门必须保留此exit code；非0时不得提交“完成”。
```

原始 snapshot SHA256 必须为 `25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250`。`scripts/generate_terminal_nmpc_ocp.py` 只是兼容 launcher；canonical generator 是上面直接调用的 landing 脚本，不存在第二个数学模型。

原 `replay`（A–D legacy对照）和 `capture` 模式仍保留兼容用途；本轮使用原snapshot的 `stationarity` 正常策略模式，不通过新capture替换固定失败请求。未指定 `TERMINAL_REPLAY_SNAPSHOT` 不能宣称promotion已运行，未指定 `TERMINAL_STATIONARITY_REPLAY` 不能宣称新增完整KKT诊断已纳入。上述配置执行完整 **9个standalone CTest targets**，目前6PASS/3FAIL；三项红灯为exact-request、完整reference、初始path39覆盖gate。Python诊断通过不允许覆盖raw!=0或改写最后两项的EXPECT。

实际本轮目录为 `build/terminal_nmpc_stationarity_20261010/`，每步命令、输入hash、PID、退出码和elapsed分别在同目录 `*.log/*.inputs.json/*.process.json/*.result.json`；不要直接重跑固定输出脚本覆盖已落盘证据。`analysis.log`首次因真实lam0=28与预期不符失败，`analysis_layout_corrected.log`保存按实际NH0=0布局重建后的5项通过；两者均保留。包回归29目标/487GTest来自新XML，colcon516为包装汇总。原生成警告和包级范围外unused-parameter警告保留，不升级依赖或改范围外源码消除它们。

### 7.1 诊断字段与不可混用的时刻

`CURRENT_policy.json`的每个attempt中，`residuals`仍是**原backend缓存**，并含actual runtime option、cache/final iterate index、statistics、末态z/u/pi/lam、缓存QP矩阵与逐attempt/累计时间。MAXITER且eval=false时cache99/out100，statistics最后行residual仍属于99；getter不会重新计算。失败candidate/未执行的candidate指标为null，非默认0成功值。

`*_final_backend.json`是原结果先落盘后的独立导数求值证据：固定版本的alias、initialize、matrix/vector evaluation后才汇总residual，NLP/QP solve与iterate update均为0。不要直接调用本版本 `ocp_nlp_eval_residuals()` 并声称自动更新了Jacobian。独立重算不得写回原backend字段，不用于candidate/history或新初始化；求值前后actual out逐位不变。

`stationarity_report.json/.npz`通过同一canonical AD与实际backend的374维stationarity、GN+LM、完整Lagrangian/切投影和通道矩阵比较。缺少中间iterate时明确不可用；reduced gradient/Hessian单列，不替代完整KKT。本节历史artifact的NH0=0与lam0=28属于当时已证实的实现缺口，legacy诊断必须按其实际布局重建，不能虚构106维乘子。当前修复版已由§8验证NH0=39/lam0=106及真实乘子，coverage通过；两种版本不能混用。

上述§7记录stationarity轮的诊断口径与历史命令，不能直接作为跨绑定版本的逐位验收。初始绑定修复轮按下节区分legacy与repaired；原raw0、四项KKT、物理门和完整请求1s门完全不变。

## 8. 初始path39修复：历史重现与修复版同输入验收

协议见[implementation plan §16](../plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md)。本轮输出目录 `build/terminal_nmpc_initial_constraint_binding_20261010_222641/`，旧stationarity RUN和原snapshot只读。先用旧二进制运行原`replay`/`stationarity`，输出指向新RUN下的`legacy_replay`/`legacy_stationarity`；旧库dladdr和hash、原NH0覆盖FAIL、旧prefix/initialization bitwise断言必须保留，不重编译旧artifact。

新生成/构建仍使用§7固定依赖及同一canonical generator，保留§7完整环境特别是`LD_LIBRARY_PATH=$ACADOS_SOURCE_DIR/lib:...`；直接裸调用二进制可能找不到`libhpipm.so`。`TERMINAL_STATIONARITY_REPLAY`指向新RUN的`replay`。在§7的cmake configure命令追加以下选项（`LEGACY`为只读旧stationarity目录，不是本RUN）：

```bash
-DTERMINAL_LEGACY_SOLVER_TEST="$LEGACY/standalone/terminal_nmpc_solver_test" \
-DTERMINAL_LEGACY_LANDING_DIR="$LEGACY/generated/landing" \
-DTERMINAL_LEGACY_REPLAY_DIR="$RUN/legacy_replay"
```

`LEGACY=build/terminal_nmpc_stationarity_20261010`需在调用cmake前解析为绝对路径。本轮`tasks.py configure`已使用全部绝对路径参数；三项供显式legacy重现和same-input gate使用，不能遗漏后把缺失测试算通过。修复版新增入口：

```bash
"$RUN/standalone/terminal_nmpc_replay" repaired "$SNAPSHOT" "$RUN/replay"
```

该入口先采集原target的fresh/reset cold，再以normal solve重放原prefix和原target，最后独立零次solve末态求值。原snapshot字节往返副本及JSON单独落盘；不把旧dual导入新106维初始布局，不因前缀candidate变化而修改原target.previous_control。`CURRENT_*.json`可继续交给§7的完整stationarity分析，`B_reset_cold/C_fresh_cold`及新旧prefix差异为独立同输入证据。入口exit0仅表示证据采集成功，收敛以默认运行的original fixed-request promotion和六场景gate为准。

初始coverage gate不只检查JSON维数，还比较h0/CasADi/原path、generated-C/Jacobian、确定性control/slew fixture和实际runtime接线。legacy专属MAXITER/bitwise测试保留在显式legacy分组；当前版本使用独立的reset/失败history契约，不强制历史缺陷继续出现。全部当前necessary targets默认运行，不skip、不设置WILL_FAIL。legacy重現计数不混入当前成功数。

本轮命令由ignored RUN中的`tasks.py`及`evidence.py`记录命令、输入hash、PID、退出码和时间；最终证据和分层计数写该RUN的索引。完整新RUN colcon按§5执行。禁止将本节命令指向旧RUN覆盖证据；禁止把EXACT、修改初值或SITL加入本次构建执行。

已执行的新RUN流程为：legacy_coverage/replay/stationarity/contract → canonical landing/math/smoke → configure/build → repaired replay → 当前完整ctest → analysis → 独立安全源码审计与隔离package_build/inventory/test/result。首次ctest中两处测试衔接错误修正后重新build并运行全部目标，最终日志为`ctest_final.log/.xml`；原ctest日志未删除。实际命令与先后时间以`*.inputs.json/*.process.json/*.result.json`为准。

当前独立计数为27/30 GTest、30/30 Python、7/10 CTest通过，另legacy1/1和scalar smoke通过；总包装8/11 CTest、exit8。原fixed request、ROLLPITCH reference和HEAVE fresh-cold raw4仍失败，不使用skip/WILL_FAIL隐藏。包级新29份XML为487/487 GTest、29/29 CTest通过，colcon516为包装合计。Binding和同输入数学/layout通过并不等于闭环READY；整体BLOCKED、未提交，详细原始数值见[当前报告C节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。

## 9. 独立GN / EXACT Hessian资格化（冻结协议与实际执行）

本节是另行授权的[implementation plan §17](../plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md)，不受§8上一轮禁止EXACT的历史措辞限制。默认config/默认GN不迁移，本轮不暂存/提交/push。新RUN=`build/terminal_nmpc_hessian_qualification_20261010_232640/`，旧RUN/固定依赖只读。所有运行经本RUN `evidence.py run <唯一名称> -- <命令>`捕获命令、PID、退出码、elapsed、log hash；旧日志不覆盖。

沿用§7的ROOT/DEPS/PY/CFG/ACADOS_SOURCE_DIR/TERA_PATH/线程/LD_LIBRARY_PATH环境，仅RUN改为新目录。共同math和scalar生成至`$RUN/generated/math`和`$RUN/generated/acados_smoke`。两臂分别调用唯一canonical generator：

```bash
"$PY" scripts/generate_terminal_landing_ocp.py --config "$CFG" \
  --acados-source "$ACADOS_SOURCE_DIR" --hessian-approx GAUSS_NEWTON \
  --output "$RUN/gn/generated/landing"
"$PY" scripts/generate_terminal_landing_ocp.py --config "$CFG" \
  --acados-source "$ACADOS_SOURCE_DIR" --hessian-approx EXACT \
  --output "$RUN/exact/generated/landing"
```

未传`--hessian-approx`保持原GN调用语义。manifest记录全有效solver options、模式、原config/数学源码/生成器和全部C/header/JSON/shared库hash；构建不改任何第三方。分别在`$RUN/gn/standalone`、`$RUN/exact/standalone`配置同一CMake/C++，`TERMINAL_LANDING_DIR`各自指向本臂，其他math/smoke/原snapshot/legacy依赖相同，`TERMINAL_STATIONARITY_REPLAY`各自指向本臂replay。两臂进程顺序执行，dladdr必须指向对应臂。

先在GN按原HEAVE adjacent测试捕获无损request和backend前cold初值至`$RUN/inputs/`，保存成功prefix/warm/cold证据和hash后才运行EXACT求解。先运行两臂无solve函数/Jacobian/实际QP Hessian门：GN对GN+LM，EXACT对完整cost+dynamics+initial/path/terminal Lagrangian+LM。零次solve独立capsule不能更改原candidate/history/raw/cache；全数值阈值沿用§17，不假定EXACT正定。数学/链接不成立即BLOCKED，不盲跑。

固定ROLLPITCH与HEAVE每臂fresh/reset各一次；normal-policy与自身HEAVE相邻回归单列；各臂六场景原3周期/消融及完整standalone顺序运行，失败exit保留且独立场景继续。完整包级安全colcon与ownership回归按§5在新RUN执行，scalar共同工具链门单列。最终独立计数、命令、hash和资格状态只取本轮证据，不把历史§7/§8计数充作本轮结果；通过也不自动改默认GN或总体BLOCKED。

### 9.1 已执行入口与当前证据

本RUN已经完成，不可重新对相同输出路径运行capture/replay或覆盖旧日志。`tasks.py`实际调度顺序为：capture_configure/build/heave → codegen_math/smoke → gn/exact_codegen/configure/build → 两臂evaluate/preflight_tests → gn/exact_replay与heave_replay → 两臂ctest → 诊断fixture最小修正/初次XML归档 → 两臂ctest_final → scalar_smoke/ownership_* → audit_package/package_build/list/test/results → collect_full_logs → 最终保护与文档索引。各命令的真实参数、PID、exit、elapsed、log hash由`*.process.json/*.result.json`保留；这些是已执行记录，不是要求继续启动计算的队列。

新增replay子命令仍使用同一binary格式：`capture-heave SNAPSHOT.bin NEW_DIRECTORY`按原GN相邻测试捕获；`evaluate VALIDATED_PREFIX.bin NEW_DIRECTORY`只在独立capsule求值，不solve/update；`qualified ORIGINAL_SNAPSHOT.bin NEW_DIRECTORY`运行固定fresh/reset与原normal-policy，prefix失败后标NOT_REACHED，可能exit1。原`capture/replay/stationarity/repaired`兼容入口保留。选择两个独立arm进程，不在同一进程载入同名solver符号。

两臂CMake另指定`TERMINAL_HESSIAN_EVALUATION`、`TERMINAL_HESSIAN_SAMPLE_RESULT`、`TERMINAL_COMPARISON_LANDING/REPLAY`及`TERMINAL_HEAVE_SNAPSHOT/REPLAY/COMPARISON_REPLAY`，将完整配置/真实Hessian/同输入和HEAVE测试纳入默认suite。失败门不标WILL_FAIL、不skip；MAXITER cache99/out100与QP早退null时刻分开。首次诊断fixture错误和JUnit长日志截断汇总错误的原日志均保留；完整原始attempt以`standalone/Testing/Temporary/LastTest.log`为准，不能从截断的JUnit system-out重建数据。

最终：独立`TERMINAL_NMPC_EXACT_HESSIAN_QUALIFICATION_FAIL`。GN27/31、EXACT17/31 GTest；两臂44/44 Python、10/13 landing CTest；含common scalar/legacy重复包装各12/15、exit8。新colcon实际487/487 GTest、29/29 CTest，516仅包装合计；独立ownership70/70、1/1，scalar通过，legacy1个case每臂重复1/1单列。EXACT五可行reference均首请求失败0周期；固定ROLLPITCH/HEAVE cold都raw2、正常prefix失败未到达target。详细指标见[结果D节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。

关键文件：`frozen_inputs.json`、`actual_results.json`、`runtime_linkage.json`、两臂`preflight/`、`replay/`、`heave_replay/`、`ctest_final.xml`、`initial_suite_archive/`、`protection_comparison_documents_final.json`与`evidence_summary.json`。唯一下一任务是EXACT首请求不收敛的部分凝聚曲率前提资格化，尚不授权新数值选项试验；默认GN/总体BLOCKED不变，不提交、不接SITL或真实控制。


## 10. 部分凝聚、PROJECT与stationarity精度资格化（2026-10-11）

当前不是合格默认迁移：`TERMINAL_NMPC_NUMERIC_CONFIGS_NOT_QUALIFIED`。协议与结果见[implementation plan §18–20](../plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md)和[验证报告E节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。canonical generator现在提供独立`--cond-ric-alg 0|1`、`--regularize-method NO_REGULARIZE|PROJECT`、`--stationarity-tol 1e-8|1e-11`；省略仍GN/cond1/NO_REGULARIZE/1e-8，冻结JSON未改。精度选项也收紧pinned HPIPM stationarity，其他三门不变。

本RUN=`build/terminal_nmpc_condensing_qualification_20261011/`已实际执行，不能重跑同名任务覆盖旧产物。三臂为：`exact`=EXACT/cond0/NO_REG，`project`=EXACT/cond0/PROJECT，`precise`=PROJECT+tol_stat1e-11。不是三套择优控制或默认配置。实际顺序：curvature原矩阵独立核查/严格门→math/scalar生成→exact codegen/configure/build/evaluate/preflight→固定ROLL/HEAVE→原完整suite→A-ATT独立参考/PROJECT核验→project codegen/build/preflight完整修正重验→固定请求/suite→precise codegen/build/evaluate/preflight→固定请求/suite→分层汇总、文档与保护。包级与ownership回归在本RUN隔离完成，求解时没有并行构建抢占CPU。

为在新的ignored目录复现构建/原固定门，可按§7环境（特别是LD_LIBRARY_PATH/单线程/固定工具链）执行下列入口。`REPLAY_RUN`必须是新目录；脚本以自身位置确定证据根目录。`evidence.py run`独占创建日志/结果，退出非0仍落盘，不自动重试或伪造通过。

```bash
ROOT=/home/j/ws_aruco_landing
cd "$ROOT"
EVIDENCE="$ROOT/build/terminal_nmpc_condensing_qualification_20261011"
REPLAY_RUN="$ROOT/build/terminal_nmpc_condensing_reproduction_$(date +%Y%m%d_%H%M%S)"
mkdir "$REPLAY_RUN"
cp "$EVIDENCE/evidence.py" "$EVIDENCE/tasks.py" "$REPLAY_RUN/"
PYTHONDONTWRITEBYTECODE=1 python3 "$REPLAY_RUN/evidence.py" before
python3 "$REPLAY_RUN/tasks.py" codegen_math
python3 "$REPLAY_RUN/tasks.py" codegen_smoke
for arm in exact project precise; do
  python3 "$REPLAY_RUN/tasks.py" "${arm}_codegen" || exit 1
  python3 "$REPLAY_RUN/tasks.py" "${arm}_configure" || exit 1
  python3 "$REPLAY_RUN/tasks.py" "${arm}_build" || exit 1
  python3 "$REPLAY_RUN/tasks.py" "${arm}_evaluate" || exit 1
  python3 "$REPLAY_RUN/tasks.py" "${arm}_preflight_tests" || exit 1
  # 只有原数学/配置/实际选项准入全部退出0才运行求解。
  if python3 "$REPLAY_RUN/tasks.py" "${arm}_replay"; then :
  else replay_exit=$?; test "$replay_exit" -eq 1 || exit "$replay_exit"; fi
  python3 "$REPLAY_RUN/tasks.py" "${arm}_heave_replay" || exit 1
  if python3 "$REPLAY_RUN/tasks.py" "${arm}_ctest"; then :
  else suite_exit=$?; test "$suite_exit" -eq 8 || exit "$suite_exit"; fi
done
```

原数值失败仍应保留：EXACT0 A-ATT raw4；PROJECT/精度臂ROLLprefix1 raw4、target未到达，replay exit1；三臂ctest exit8。不能使用`set -e`误将首臂必要失败后的独立臂标成“未测试但PASS”，也不能跳过preflight失败继续求解。不同独立臂配置比较仍从完整JSON/公共generated C/实际链接核验；新结果不会自动等于本RUN计数。复制的任务脚本显式固定旧输入和comparison位置，没有capture或input搜索。

zero-solve evaluator除原H_L+LM/梯度/actual初始乘子外，还读取真实cond_ric、QP ric、cond_N、regularizer enum/callback/epsilon，保存pre/post-regularization矩阵、非Hessian不变性和真实NLP/QP四容差。新精度臂这些字段缺失即FAIL，旧历史artifact兼容不用于代替新资格。原逐元素矩阵/梯度/有限差分、candidate/history/完整请求1s门均保持。

最终证据入口：`curvature/summary.json`、`curvature_strict_gate.log`、`aatt_reference/`、`actual_results_final.json`、`runtime_linkage_final.json`、三臂`ctest.xml`/`preflight/`/`replay/`/`heave_replay/`/完整`standalone/Testing/Temporary/LastTest.log`、全部`*.result.json`、`frozen_inputs.json`、`protection_comparison_documents_verified.json`、`evidence_summary.json`。旧两臂actual_results.json和错误preflight日志/XML保留，不覆盖。

当前独立计数为EXACT0 30/31 GTest、45/45 Python、12/13 landing CTest；PROJECT29/31、47/47、11/13；精度臂29/31、48/48、11/13。新安全包级487/487及29/29；ownership70/70及1/1；共同scalar与legacy重复单列。下一实现为统一曲率触发PROJECT并重新接受全部原固定门；之后新增固定绝对终端时刻的完整离线演练。默认GN不迁移、不stage/commit/push，不接production/PX4/SITL，实际接触/反弹/实时资格仍待独立证据。


## 11. 统一曲率触发PROJECT：构建与验收契约（编码前冻结，2026-10-11已执行）

理论/输入输出/判定门先冻结在[implementation plan §21](../plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md)。现有Eigen3、GTest、CasADi3.6.7、pinned acados/HPIPM/BLASFEO复用，无新依赖或第三方修改。C++ helper只在现ROS-free solver实现，公开header使用opaque acados指针；production CMake不登记此源。新增offline CMake选项TERMINAL_CURVATURE_GUARD默认OFF，solver_test/closed_loop_test/replay三个目标同flag；ON必须搭配标准EXACT/cond_ric0/PROJECT/tol1e-8库，callback身份/实际epsilon与options先检查。

新RUN=`build/terminal_nmpc_curvature_guard_qualification_20261011/`。沿用§7固定ROOT/DEPS/PY/CFG/ACADOS_SOURCE_DIR/TERA_PATH/单线程/LD_LIBRARY_PATH。共同生成math、scalar与标准PROJECT landing OCP；control/guarded两个standalone目录链接同一库，CMake分别-DTERMINAL_CURVATURE_GUARD=OFF/ON。原ROLL/HEAVE及合法prefix从旧冻结RUN只读引用，comparison优先相同库的control，旧EXACT0保持只读参考。

构建参数沿§10全部原15项回归，ON新增guard零solve数学模块测试及独立NumPy门，不关闭原必要目标。先evaluate合法prefix+guard synthetic QP fixtures（不NLP/QP solve），核对全部值/Jacobian/绑定、全有效JSON、actual H_L+LM/PROJECT及guard原始/修改后矩阵、结构/有限性/近零/两capsule/lifecycle。仅这些准入PASS后依次运行固定requests/六场景/消融及完整suite；数值失败退出仍保留。每次操作由evidence.py独占创建唯一日志、command/PID/exit/elapsed/hash，不能覆盖旧目录。

guard计算、矩阵/trace复制计入原完整请求1s开发门。callback事件仅是当前线性化的正则化调用，不等同QP solve次数；末态actual与预测candidate terminal继续分开，冲击代理仍非碰撞/反弹实测。完成实现后本节补全实际命令/产物/hash/计数与结论，再做最终保护。默认GN不迁移、不stage/commit/push，不接production或SITL。

### 11.1 本轮实际执行与复现

本轮`TERMINAL_NMPC_CURVATURE_GUARD_NUMERIC_QUALIFIED`：guarded 42/42 GTest、48/48 Python、14/14 landing CTest（16/16含legacy/scalar），control 30/32、48/48、11/13（13/15），失败exit8/原ROLL prefix exit1保留。相关包487/487、29/29与ownership70/70、1/1通过；331条独立事件记录通过。完整时段仍未验收，详见[报告F节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。

命令来自新RUN的tasks.py和各*.result.json，不手工推断PASS。生成共享库EXACT/cond0/PROJECT/tol1e-8 SHA=`b73525a8abdba0d863a5c78e00ab57a616afc419e1d4cf2b4d3e0913552224e7`；control/guarded仅CMake guard OFF/ON不同。新复现须复制tasks.py/evidence.py、review.py、guard_collect.py、reference_tools_review_final两文件到另一个新的build/<RUN>目录，review/evidence中的保护输入仍只读；沿§10完整env运行，不复用已存在log名，不直接运行当前已填满RUN的tasks重复覆盖。qualification_contract.json必须在fixture执行前冻结。

实际依赖顺序：codegen_math/codegen_smoke/guarded_codegen(shared landing) → 两臂configure/build → guarded_guard_math(fresh math_preflight cwd) → 两臂evaluate合法冻结prefix → 两臂preflight6门与独立NumPyfixture/zero样本 → control/guarded原replay与heave_replay → 两臂完整ctest → 独立所有记录事件 → audit_package/package_build/package_test/package_results及ownership配置/构建/test → 只读collect → 文档/protection/index。每步骤的完整argv/exit/PID/耗时/hash均在本轮*.process.json/*.result.json。fresh RUN的tasks.py guarded_evaluate直接写preflight_final，与configure一致；collect入口直接使用guard_collect.py。旧nested日志失败保留。最终源码又在review_final独立阶段重建/求解/全门重跑，旧完整LastTest/GTest XML已保存为pre_review_suite_archive/并核对SHA。

最终完整CMake argv在guarded_configure_review_final.result.json与control_configure_review_final.result.json；三执行目标来自对应*_build_review_final。预检目录分别为control/review_final/preflight与guarded/review_final/preflight_final；replay/heave_replay读取各arm/review_final对应目录，guard数学模块cwd为guarded/review_final/math（-DTERMINAL_GUARD_MATH_WORKDIR）；完整suite分别*_ctest_review_final.result.json和各arm/ctest_final.xml。原所有必要GTest保留；guard模块单独wrapper，预检与最终模块重复计数分开。

当前最终阶段的独立命令（沿既有PY/单线程env，使用新的output目录）：

```bash
"$PY" "$GUARD_RUN/reference_tools_review_final/guard_reference_suite.py" \
  --root "$GUARD_RUN" --artifact-phase review_final \
  --fixture-dir "$GUARD_RUN/guarded/review_final/math/guard_math_cases" \
  --last-test-log "$GUARD_RUN/guarded/standalone/Testing/Temporary/LastTest.log" \
  --output-dir "$GUARD_RUN/independent_review_final_reference"
"$PY" "$GUARD_RUN/guard_collect.py" \
  --artifact-phase review_final --ctest-xml-suffix final \
  --output actual_results_guard_final.json --linkage-output runtime_linkage_guard_final.json
```

GUARD_RUN取本节新RUN绝对路径；当前目录已有以上文件，不可原名重跑，所有命令仍应由evidence.py run唯一名字捕获。新的首次复现用tasks.py默认无phase流程，reference suite省略artifact-phase/fixture-dir即可读取首次standalone cwd；collector默认无phase并创建actual_results_guard.json。跨重复phase必须给新math cwd及一致的preflight/replay路径，不能覆盖原fixtures。own HEAVE包含在同一独立suite中，严格读取选定完整日志的唯一marker，不glob历史目录。参考不调用CasADi/acados/solve，不放宽原矩阵门或增加自动故障名单。最终331事件通过，actual_results_guard_final.json同时索引最终runtime/preflight、共享库、当前二进制、完整求解时间和真实输入identity。full evaluator仍检查调用前后primal/dual逐位保持；缓存Hessian不冒充原H。

NUMERIC_QUALIFIED只覆盖本冻结N20/.05/known-synthetic问题与原必要门。默认GN/config和guard默认OFF未迁移；下一次N20→1全时段wrapper须先冻结新I/O/layout和独立验证，不以本轮.15/.10s fixture推断实际触地、反弹、实时或B/C资格。所有旧禁止生产/SITL/动态接触/正式采集限制保持，仍不stage/commit/push。


## 12. 固定终端时刻完整离线闭环的隔离构建（编码前冻结）

理论/输入输出/验收门见计划§22。新增内容只在offline test目录，production CMake/YAML与默认GN保持。固定依赖沿用§2，不生成/覆写旧库，不触发ROS/PX4/Gazebo。以下ROOT为实际checkout的当前目录，不硬编码用户路径；RUN须为新目录且旧证据只读。本轮输出RUN=`build/terminal_nmpc_full_duration_20261011`。

```bash
export ROOT="$PWD"
export RUN="$ROOT/build/terminal_nmpc_full_duration_reproduction"
# 入口先要求ROOT/build下的新目录；已有目录会在mkdir/configure/build之前exit2拒绝。
python3 "$ROOT/build/terminal_nmpc_full_duration_20261011/reproduce_full_duration.py" "$RUN"
```

完整原数学/stationarity/preflight/replay门还需§11的原只读比较路径，本RUN tasks.py记录具体配置与每次运行命令/退出码/log/hash，未运行门明确NOT_RUN。新增option默认OFF，ON要求guard ON；纯plant/math先行，完整episodes/消融独立CTest入口，fresh工作目录防覆写。产物为三个新C++测试（plant、shrinking、full_duration）及JSON/矩阵/独立Python结果；无新库依赖。原N20 suite、固定ROLL/HEAVE和short fixture必须一起回归；包级/ownership按§5仅安全已审计targets隔离重建。数值或plant实际失败均保留，无重试救援/阈值搜索。


### 12.1 本轮实际收口与精确复现索引

状态`TERMINAL_NMPC_FIXED_T_PRECONTACT_CLOSED_LOOP_QUALIFIED`，范围仅KNOWN_SYNTHETIC/NOMINAL_IDEAL_RATE/precontact，完整五场景5/5、证书1/1、消融实际3/4（A-CP raw2/.25s保留）。原42+新增22 GTest、48 Python、22不同CTest门全部通过；详见报告G节及RUN actual_facts.json。上述入口从归档的完整argv映射新RUN，保持旧库/输入只读，依次执行原16门、allN零solve、完整场景/模式与独立actual评价；拒绝已有目录后才创建日志。包级与ownership仍按§5独立运行。该新便利脚本只做语法/拒绝已有目录验证，实际资格证据来自本轮各独立命令，并非又重复一遍完整实验。

完整configure argv取`configure_original_final.result.json`。新复现须换成新的ROOT/build/<RUN>，将该argv中本RUN路径全部映射到新RUN，保持旧QUAL/library/REF/default config只读；复制本轮evidence.py/allowlist.json/环境清单与执行工具，所有日志/fixtures用唯一新名。实际先后顺序及退出码为：

1. configure/build（最终source的whole-snapshot兼容修正）→plant12例。
2. evaluate合法冻结prefix到`original_final/preflight`（zero solve）→preflight6/6。
3. 原ROLL replay到`original_final/replay`、HEAVE到`original_final/heave_replay`→全部原16门；guard数学cwd为`original_final/guard_math`。
4. allN math/独立Python（math_preflight）及1029故障coverage审计→PASS。
5. configure只改shrinking数学cwd为math_regression→full_duration_final -R完整3入口（CTest自动前置math+Python，5包装）。
6. mode_time_supplement单独cwd/3calls（正式fresh全suite已包括这个追加TEST，单独结果不能重复计数）。
7. 独立事件、独立连续plant重算、安全包/ownership、collect、文档/保护。

精确命令见`run_final_full_preflight.py`、`run_full_duration_phase.py`、`run_mode_probe.py`与所有*.result.json；这些脚本以当前归档输出名运行会O_EXCL拒绝，必须复制到新RUN并映射phase路径，不能直接覆盖旧RUN。最后原Python完整输出只读复核使用`--test-output-size-passed 100000000`，无新增solve。新math/harness重复均为复现，独立实验数不叠加。

独立event命令参数`--require-horizons`为20个空格分隔整数，`--expected-injected-file`仅预登记lifecycle_injected.json精确路径；不能扩大自动失败名单。独立actual命令：

```bash
env PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 MPLCONFIGDIR=/tmp/full_duration_mpl python3 "$RUN/full_duration_collect.py" \
 --run "$RUN" --output-dir "$RUN/independent_actual_review" --plot
"$PY" "$RUN/test_shrinking_result_reference.py" \
 --math-reference "$ROOT/src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/test_shrinking_curvature_reference.py" \
 --results "$RUN/full_duration" "$RUN/lifecycle_supplement" \
 --expected-injected-file "$RUN/full_duration/lifecycle_injected.json" \
 --require-horizons 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 \
 --output "$RUN/final_actual_event_reference.json"
```

独立actual输出目录及event输出必须新建；首次fresh全suite的模式补充记录已经位于full_duration，省略额外lifecycle_supplement目录即可，不能引用未运行目录。冲击代理与actual末态/失败prefix分开；interval仅数值包络，所有physical/KKT/history/deadline门保持。默认production不启用这些offline入口，未stage/commit/push或运行SITL。


## 13. 接触不确定集合收紧隔离构建（编码前冻结）

理论、坐标、假设和量化门见[接触集合收紧](../reference/CONTACT_UNCERTAINTY_TIGHTENING.md)。新pure math不改NMPC生成库/config、冻结baselines或production控制入口。ROOT为实际checkout当前目录，RUN必须新建；旧完整1秒证据只读用于integration。

```bash
export ROOT="$PWD"
export RUN="$ROOT/build/contact_uncertainty_tightening_reproduction"
cmake -S "$ROOT/src/aruco_precision_landing_cpp/test/contact_uncertainty_offline" \
 -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release \
 -DPython3_EXECUTABLE="$ROOT/build/terminal_nmpc_readiness_20260918/venv/bin/python" \
 -DCONTACT_FULL_DURATION_EVIDENCE="$ROOT/build/terminal_nmpc_full_duration_20261011/full_duration"
cmake --build "$RUN/standalone" -j2
env PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 ctest --test-dir "$RUN/standalone" --output-on-failure \
 --test-output-size-passed 100000000 --output-junit "$RUN/standalone/ctest.xml"
```

依赖现有Eigen3/GTest、C++17、CMake、Python/NumPy（实际版本保存）；不requireROS/acados。预期contact_uncertainty_tightening_test、contact_uncertainty_probe和reference/integration JSON。新输出exclusive创建，不能覆写已填满的RUN。package回归沿§5审计安全targets，新增同名纯数学测试，用独立新build/install/log；不执行launch/SITL。每命令/环境/exit/log SHA保存在RUN。当前只完成点集合代数验收，窗口/四态完整任务仍下一工作。


### 13.1 本轮真实构建、结果与严格拒绝语义

新RUN=build/contact_uncertainty_tightening_20261011；最终隔离目录standalone_resolved，其configure_resolved/build_resolved/resolved_suite的完整argv与退出码均保存。3/3门通过，12/12 GTest；独立reference=200+20mean、11,000扰动、1,440单调、200零集合；readonly integration=3,760点/11,280行（3条原不可行输入INVALID保留），不得把包装通过称为全点feasible。gate/公式/原失败均见报告。

实际版本GCC11.4.0、Eigen3.4.0、GTest1.11.0、CMake3.22.1、Python3.10.12、NumPy1.26.4；Python版本由§2 lock环境提供。本模块独立构建不要求acados/CasADi，示例只是复用已记录Python路径。若新环境无旧venv，可新建venv仅安装numpy==1.26.4并将Python3_EXECUTABLE指向它；其余系统依赖按现有系统来源安装cmake/g++/libeigen3-dev/libgtest-dev，不覆盖既有环境。旧完整episode证据不存在不能虚构集成PASS，先按§12再生到新目录并传给CONTACT_FULL_DURATION_EVIDENCE。

物理margin维持原门；新增SO(3)mean单位范数64epsilon入口及严格数值分辨预算1e-9+2e-12*abs(lower)，边界未分辨不返回可用点证据，负margin不裁0。零集合返回名义margin但精确边界可能拒绝，该经验预算不是总roundoff证明。新失败输入全部保留，不调整原solver容差/失败request。

package最终使用§5同样完整命令、新build/install/log，package_tasks.py会先审计30个纯C++ targets再执行，仅取package_*_resolved结果；499例+30包装=colcon529，独立12例与package重复不累加。初版以及两次collector字段错误、数值边界失败保存；新复现须用全新RUN，exclusive JSON拒绝覆写。当前qualified范围仅pointwise development，剩余连续window/四态链见NEXT §10。


## 14. 接触规划预测输入与区间时间契约（编码前冻结）

理论见[CONTACT_PREDICTION_CONTRACT](../reference/CONTACT_PREDICTION_CONTRACT.md)。新guard复用已验point tightening，只接受显式offline known-synthetic资格；runtime/未校准/empirical marginal全部fail closed，旧predictor heuristics不变。新源码不接ROS/PX4或发布控制。

```bash
export ROOT="$PWD"
export RUN="$ROOT/build/contact_prediction_contract_reproduction"
cmake -S "$ROOT/src/aruco_precision_landing_cpp/test/contact_prediction_offline" \
 -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release \
 -DPython3_EXECUTABLE="$ROOT/build/terminal_nmpc_readiness_20260918/venv/bin/python"
cmake --build "$RUN/standalone" -j2
env PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 ctest --test-dir "$RUN/standalone" --output-on-failure \
 --test-output-size-passed 100000000 --output-junit "$RUN/standalone/ctest.xml"
```

依赖版本/安装来源沿§13/13.1及§2，guard纯C++构建只用Eigen/GTest，Python独立参考只用NumPy1.26.4。产物为新guard GTest、原tightening GTest及独立参考记录；结果exclusive创建，已有输出目录不得复用。package按§5新隔离build/install/log仅审计安全纯C++ targets，新增guard test。精确argv/环境/PID/exit/log/hash保存新RUN。源状态、旧七RUN、全索引与默认配置/冻结基线均保留。source信任门/时间模型先冻结后编码，运行所有异常/独立参考/关联回归；真实joint/PX4/接触不由本模块解除。

§14 configure增加`-DCONTACT_FULL_DURATION_EVIDENCE="$ROOT/build/terminal_nmpc_full_duration_20261011/full_duration"`以运行只读完整时段输入integration（独立第4个CTest）；不提供时只执行两GTest与独立development参考。新contact_prediction_probe仅stream纯数学，不包含solver/plant，完整输入来源与输出行数/hash由独立Python保存。

### 14.1 本轮真实结果与复现索引

新RUN=`build/contact_prediction_contract_20261011`，状态CONTACT_PREDICTION_INPUT_AND_TIME_TUBE_VERIFIED。实际configure_final/build_final/final_suite到standalone_final，4/4门通过（guard25、旧point12、development、readonly history）；追加信任边界corner测试仅GTest源码变化，build_corner_tests/corner_tests最终25/25，guard/独立Python不变。package_build后package_build_final重建更新GTest，package_test/results最终524/524 GTest与31/31 CTest，colcon555=524+31，重复不叠加。精确命令、环境/退出码、XML/首次失败/源与artifact manifest见RUN和报告。

参考240mean/7,200扰动/720单调/18拒绝；只读3,760点/11,280行中66个strict H候选端点和1个原envelope异常保持拒绝，余11,079行逐项复核，不可称全部window可行。完整原node_times_s/epoch_origin_s是历史candidate时钟来源，不按节点数猜网格；active N2也使用原时间字段。全部packet资格仅新显式known-synthetic fixture，非production校准。runtime joint/execution为空，当前真实H=0；新solve/command/plant=0。

§14示例中加入CONTACT_FULL_DURATION_EVIDENCE以运行第4门；产物contact_prediction_probe、contact_prediction_guard_test、contact_uncertainty_tightening_test及两个独立JSON。若不提供旧证据，只能声明3门且不能声明history PASS。系统依赖/venv安装版本按§13.1/§2；package按§5同完整环境，仅审计31纯C++ targets，新build/install/log，ctest -R '_test$'；包可编译节点但测试不启动节点。新RUN必须完全新建，勿对本RUN已exclusive输出重复执行；用文档示例新路径复现。原有unused parameter warning保留。

当原double网格absolute-relative余差超H时实际拒绝，匹配预算只吸收已计入time radius的anchor数值差，不能扩大trusted horizon。连续区间/形式化roundoff/完整任务链仍未获资格；SYSTEM§14.4与NEXT§10同步，真实PX4与所有flight/接触禁令保持。

## 15. 连续接触前路径覆盖隔离构建（编码前冻结）

[理论/输入输出/公式/验收](../reference/CONTACT_APPROACH_COVERAGE.md)先冻结，再新增contact_approach_coverage.hpp/.cpp及普通GTest。复用point/prediction/nominal模型，不改旧guard、library/config或baseline。独立test/contact_approach_offline links既有contact/nominal/tightening/guard +新coverage，不requireROS/acados；纯stream probe与NumPy/Decimal独立参考无新依赖。工具链安装/来源沿§2/13.1（GCC11.4、Eigen3.4、GTest1.11、CMake3.22、Python3.10、NumPy1.26.4），package按§5安全C++ target audit，新build/install/log，不启动node/launch/flight。

```bash
export ROOT="$PWD"
export RUN="$ROOT/build/contact_approach_coverage_reproduction"
cmake -S "$ROOT/src/aruco_precision_landing_cpp/test/contact_approach_offline" \
 -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release \
 -DPython3_EXECUTABLE="$ROOT/build/terminal_nmpc_readiness_20260918/venv/bin/python" \
 -DCONTACT_FULL_DURATION_EVIDENCE="$ROOT/build/terminal_nmpc_full_duration_20261011/full_duration"
cmake --build "$RUN/standalone" -j2
env PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 ctest --test-dir "$RUN/standalone" --output-on-failure \
 --test-output-size-passed 100000000 --output-junit "$RUN/standalone/ctest.xml"
```

预期新coverage、旧prediction/point三个GTest，加development与只读history两Python入口；产物exclusive，不覆写旧RUN。必须记录每argv/环境/PID/exit/log/XML、源码/依赖SHA、首次失败和所有拒绝，新solve/command/plant=0。旧八个证据树、全index/HEAD/dirty、默认config和冻结baseline保护。省略CONTACT_FULL_DURATION_EVIDENCE只能声明模块development，不能伪造完整integration。outward新算术不证明旧point/积分总roundoff；runtime/formal joint资格仍空，所有禁令保持。
### 15.1 本轮真实构建、结果与复现索引

实际RUN为`build/contact_approach_coverage_20261011`；按上文相同配置在standalone_unit（初始三GTest）、standalone_reference（首次五门）及最终standalone_final隔离构建。最终configure_final/build_final/final_suite均exit0，5/5 CTest包含coverage23/guard25/point12和独立development/history两个Python入口。development160计划/9,600内部joint样本/1,008单调/10拒绝，Decimal3,504cells；history522计划/51合法评价/471严格拒绝/4,974 Decimalcells。原候选没有联合正余量路径证据；五原可行actual全1秒的零/小集合path/terminal通过仅为只读评价。真实细节/全部原拒绝见[报告](../results/CONTACT_APPROACH_COVERAGE_VALIDATION.md)。

复现上文Python环境缺失时按§13.1新建venv并安装numpy==1.26.4，显式设置Python3_EXECUTABLE，不依赖手工环境。history除了CONTACT_FULL_DURATION_EVIDENCE还只读依赖上一轮`build/contact_prediction_contract_20261011/standalone_final/historical_integration.json`及其源SHA（严格H66）；缺失时先按§14在独立新目录复现相应证据并将该只读报告置于约定依赖路径，不可假填或覆盖已有旧RUN。缺历史fixture可省略CONTACT_FULL_DURATION_EVIDENCE执行4个development入口，但不能称5门integration通过；新环境完整集成需要此前证据链。所有Python结果独占写入；重测须换全新目录。

package按§5配置ROS2 Humble、px4_msgs、OSQP1.0.0/OsqpEigen0.11.2，新colcon_build/install/log并先审计safe_package_audit（32个C++targets），使用-R '_test$'；package_build/package_test/package_results exit0、547 GTest/32 CTest，raw579。这里仅编译node，测试未启动任何node/launch/flight。实际工具链版本及逐命令输出存actual_facts.dependency_versions；无新增依赖，standalone不需ROS/acados/CasADi。

每argv/env/PID/exit/elapsed/log SHA记录在新RUN。qualification_contract/terminal_binding_contract/scalar_enclosure_contract在各实现前登记；初始版本无测试失败，before_scalar_enclosure保存原core/XML，before_strict_collector保存首轮独立源/两PASS JSON。最终collector加强所有拒绝原因及原辅助history核验后新目录五门全通过。protection_comparison_final/source_manifest_final/artifact_manifest_final/qualification_decision提供八个旧RUN、范围外dirty、HEAD/branch/全index和14文件allowlist核对。新h/M包络不能证明旧point/ODE的formal总roundoff，runtime/realH和所有授权边界不变。

## 16. 前瞻候选控制rollout隔离构建（编码前冻结）

[理论/输入输出/联合误差传播/验收](../reference/CONTACT_CANDIDATE_ROLLOUT.md)先冻结。新contact_candidate_rollout.hpp/.cpp只复用已验nominal/guard/coverage，不requireROS/acados或新依赖。test/contact_rollout_offline独立CMake建四个GTest、stream probe及NumPy/Decimal参考；fixture显式known-synthetic future forecast，非actual state回放。原未通过候选、原失败请求/原配置与全部历史RUN只读。

```bash
export ROOT="$PWD"
export RUN="$ROOT/build/contact_candidate_rollout_reproduction"
cmake -S "$ROOT/src/aruco_precision_landing_cpp/test/contact_rollout_offline" \
 -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release \
 -DPython3_EXECUTABLE="$ROOT/build/terminal_nmpc_readiness_20260918/venv/bin/python" \
 -DCONTACT_FULL_DURATION_EVIDENCE="$ROOT/build/terminal_nmpc_full_duration_20261011/full_duration"
cmake --build "$RUN/standalone" -j2
env PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 ctest --test-dir "$RUN/standalone" --output-on-failure \
 --test-output-size-passed 100000000 --output-junit "$RUN/standalone/ctest.xml"
```

依赖版本/安装/来源/新venv沿§2/13.1；独立只用C++17/GCC11.4、Eigen3.4/GTest1.11、CMake3.22、Python3.10/NumPy1.26.4/stdlib Decimal。package沿§5全新build/install/log及安全C++ target审计。预期四GTest及development/history两个Python入口（完整6门），所有JSON/日志独占创建，argv/env/PID/exit/elapsed/hash保存。history读取上轮coverage历史JSON及其只读源HASH保留原471/66拒绝；缺历史证据不能声称完整integration。旧九RUN、全部index/HEAD/branch/范围外dirty与冻结基线保护。只有新模块真实通过才同步当前结果，runtime/formal flag及运行禁令不变。
### 16.1 本轮真实结果与精确复现索引

实际RUN=`build/contact_candidate_rollout_20261011`。standalone_unit首次4/4 GTest，standalone_reference首次完整6/6；source_lineage_audit_contract冻结后补齐原candidate初始/动态/history1e-8独立逐值核对及原request epoch/sequence关联，C++core/tests不变。standalone_final按上文相同参数全新构建并实际6/6通过（新18/原23/25/12，以及development/history两Python）。100开发请求含20完整1s、9,920 joint端点draw/300单调/8拒绝；开发5,140/历史53,100步严格Decimal及解析mean验证。495新前瞻rollout合法计算；零/小/大球联合正余量151/148/0只是条件记录，原失败/471 cell/66 H拒绝不改写。

精确argv/env/PID/exit/log/elapsed/hash在configure_unit/build_unit/first_unit、configure_reference/build_reference/first_reference_suite、configure_final/build_final/final_suite及package/collect等独占文件。JSON输出已存在必须换全新目录。初次注册脚本匹配错误（多行CMake）保存initial_registration_failure；首次所有测试通过，before_source_lineage_audit保存原Python/两个首次PASS JSON，补强审计后最终新目录全门通过。

history除CONTACT_FULL_DURATION_EVIDENCE外还只读依赖`build/contact_approach_coverage_20261011/standalone_final/historical_integration.json`（原471 cell/66 H拒绝）及其源SHA；缺失时按§15在独立目录再生对应证据，不假填/覆写旧RUN。缺历史fixture可以省略CONTACT_FULL_DURATION_EVIDENCE，只运行5个development入口，不能宣称6门integration通过。Python/NumPy新venv安装、系统Eigen/GTest/编译器来源与环境沿§2/13.1，明确设置Python3_EXECUTABLE；无新依赖。

package按§5新colcon_build/install/log及safe_package_audit33个纯C++targets，仅-R '_test$'；package_build/package_test/package_results exit0、565 GTest/33 CTest（raw598）。未启动node/launch/SITL。版本逐命令输出在actual_facts.dependency_versions，旧unused parameter warning保留。九个旧RUN、全index/HEAD/branch/范围外dirty及14文件allowlist由protection_comparison_final和source/artifact manifest核对。新numeric rollout不授予runtime/真实H/COMMIT、formal ODE或真实接口/contact资格。

## 17. 同请求终端候选绑定的离线隔离构建（编码前冻结）

先读[输入输出及推导](../reference/CONTACT_TERMINAL_CANDIDATE.md)。模块只登记到新的 contact_terminal_offline standalone，不加入 production library/controller，不改默认GN/guard OFF；没有新依赖。复用§2的 GCC11/Eigen3.4/GTest1.11/CMake3.22、pinned acados v0.4.0 及既有 qualified EXACT/cond0/PROJECT 库。源落在 include/src/contact_terminal_candidate，tests 在 test/contact_terminal_offline；依赖原 rollout/prediction/coverage/point/nominal 和 solver。测试只使用显式解析合成源，不启动 ROS/PX4/Gazebo。

```bash
export ROOT="$PWD"
export RUN="$ROOT/build/contact_terminal_binding_reproduction" # 必须为全新目录
mkdir "$RUN"
export DEPS="$ROOT/build/terminal_nmpc_readiness_20260918"
export QUAL="$ROOT/build/terminal_nmpc_curvature_guard_qualification_20261011"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cmake -S "$ROOT/src/aruco_precision_landing_cpp/test/contact_terminal_offline" \
 -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release \
 -DACADOS_PREFIX="$DEPS/deps/acados" \
 -DTERMINAL_LANDING_DIR="$QUAL/shared/generated/landing" \
 -DPython3_EXECUTABLE="$DEPS/venv/bin/python"
cmake --build "$RUN/standalone" -j2
ctest --test-dir "$RUN/standalone" --output-on-failure -j1
```

运行新实际 solver 测试、四个原数学 GTest、独立 Decimal/NumPy reachability 三类门；全部数值阈值见理论，不略过失败或用其它输入救援。产物为新模块和实际 request/result/witness/packet/source identity JSON、reachability cases/独立 JSON、GTest XML/CTest日志。输出证据独占拒绝覆盖，重复时必须 fresh build/cwd。

原 NMPC 完整入口按§12，只读原固定 ROLL/HEAVE/config/库，所有可写输出映射新RUN，warm/cold/reset/失败history门不删。安全包级按§5在新的colcon build/install/log中审计只运行纯C++targets（不 launch/node）。构建指南需以上旧依赖和 qualified库；缺失时先按§2/§11复现同冻结资格，不能替换最新库或仅编译宣称通过。commands/process/exit/log/hash 由新RUN evidence.py独占记录；最终同步系统总览、NEXT、两README和报告。当前预期 gate 结果尚未执行，不宣称PASS。

### 17.1 当前执行索引与复现边界

CONTACT_TERMINAL_REQUEST_BOUND_WITNESSES_VERIFIED，实际最终22新GTest及四原math模块共100/100、独立参考与六CTest全部通过。新RUN build/contact_terminal_binding_20261011 的standalone_bound_final为最终当前源码/不同T来源复用结果；standalone/first_suite失败、standalone_final19例、standalone_view_final20例、standalone_source_final22例同T结果均只读保留，不混计。全部configure/build/bound_final_suite result/log给出真实argv/env/exit；复现必须新的RUN/cases，不在这些目录覆写。

新class公开输入/上下文见理论：source sequence与request_sequence独立，完整当前initial误差/physics/whole界及held策略必须逐值匹配才能view；没有窗口任务/命令或production注册。独立参考自动检查400 Decimal、8,000解析draw、保存原请求/完整source/候选控制/不同T和全区间运动界；geometry门仍0.01m/thrust30N，KKT1e-7/dynamics-history1e-8及coverage旧门不变。两个first-failure协议与view先行复现XML均保留，不借输入变更改写原失败。

原相关回归通过新RUN/regression.py从上一冻结完整configure argv映射所有可写路径至新RUN/regression，依次configure/build、evaluate合法prefix、预检6门、原ROLL与冻结HEAVE qualified replay、全部22CTest（含N20→1/完整场景/消融）。该脚本当前RUN已填满不可原名再次执行；复制到新RUN并将ROOT/run初始化改为新的目录，旧QUAL/失败bin/default只读。实际65个GTest含legacy1；不替代新四态完整闭环。package_tasks.py先audit33纯C++targets，再build/test/results，实际565+33=598。公开header改变后增量install核对SHA，package测试代码/生产注册未变。

whole evaluate保存13条mean/P95/max 17.140/25.518/26.807ms，仅1s离线门；constructor/view独立调用，不是PX4采用延迟或WCET。当前GCC11.4/Eigen3.4/GTest1.11/CMake3.22.1/Python3.10.12/NumPy1.26.4和qualified库沿§2/§11，无新依赖。最终source/产物/protection/实际事实与qualified library SHA记录在新RUN，详见[报告](../results/CONTACT_TERMINAL_CANDIDATE_VALIDATION.md)。

最终收口补充：原22主入口6/6保留；新增同一个真实有效N20→19反馈的warm control臂与view拒绝后的cold臂，相邻history模块单独1/1，合计23不同新GTest。公开核心和包级模块不变。capture draw的I姿态/thrust/杆臂一致性审计修正只在独立Python，最新independent_capture_physics_final.result.json及independent_reference_physics_final.json为权威；其余gate和真实solver输入不变。当前完整新复现执行23例和修正后的Python，旧已填cases不原名重跑。


## 18. 有限接触窗口与四态离线任务（前置构建契约及实际收口）

理论见[CONTACT_WINDOW_TASK](../reference/CONTACT_WINDOW_TASK.md)。本模块只在新的standalone登记，不接入ROS/PX4，不改生产package CMake或冻结baseline。无新依赖；沿§17的GCC11.4/Eigen3.4/GTest1.11/CMake3.22/Python3.10与pinned acados/qualified landing库。本standalone实际使用system Python3.10.12/NumPy1.21.5（系统python3-numpy），原NMPC参考工具仍使用已固定venv NumPy1.26.4；不要混用版本计数，缺依赖按§2现有来源复现。命令要求新且空的RUN，不能重用filled cases：

```bash
ROOT="$PWD"
RUN="$ROOT/build/contact_window_task_reproduce"
ACADOS_PREFIX="$ROOT/build/terminal_nmpc_readiness_20260918/deps/acados"
LANDING="$ROOT/build/terminal_nmpc_curvature_guard_qualification_20261011/shared/generated/landing"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export LD_LIBRARY_PATH="$ACADOS_PREFIX/lib:$LD_LIBRARY_PATH"
cmake -S src/aruco_precision_landing_cpp/test/contact_window_offline -B "$RUN/standalone" \
  -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DACADOS_PREFIX="$ACADOS_PREFIX" -DTERMINAL_LANDING_DIR="$LANDING"
cmake --build "$RUN/standalone" -j2
ctest --test-dir "$RUN/standalone" --output-on-failure --output-junit "$RUN/ctest.xml" -j1
```

预期新ContactWindowTask static library、真实solver GTest、原ownership两GTest、原binder及其四数学GTest/Python、完整tasktrace Python；cases独占拒绝覆盖。新接口仅明确合成offline：调用者给当前feedback和固定deadline/explicit scale，不可给外部candidate。按理论§验收实际运行，保存argv/env/退出码/log、每tick候选及original request/result、完整命令链/actual plant和独立评价。未完成入口不标PASS。原NMPC22门复用新RUN内隔离regression命令，safe package纯C++ `_test$`选择器，不执行node/launch/SITL；完整colcon命令沿§17与本RUNpackage_tasks.py。


### 18.1 当前源码实际收口与复现索引

CONTACT_WINDOW_TASK_OFFLINE_PRECONTACT_VERIFIED；最终当前源码在 build/contact_window_task_20261011/standalone_complete_final，configure_complete_final/build_complete_final/suite_complete_final真实exit0。完整10/10 CTest（新22+owner70+旧math/binder101=193 GTest，另2 Python）已运行；window_reference.json检查同次真实完整task请求/结果/source/owner/u0及独立plant/接触指标与完整返回后计时。first suite5/20、epoch修正20/20但JSON失败、owner反例2失败、独立e_v比较失败、final22/22+修正Python分别保留；已有filled cases不可再原名执行。最新全套当前源码一次10/10成立，历史失败仍在。

公开接口只有明确synthetic策略/packet/current/request和独立reference；无外部candidate晋升、无publisher或自动复位。首次owner对象绑定，new task不能接用已有active，人工/clock/mission ABORT锁存；source误差球及全界不能默默缩小。完整五场景每20周期，10独立approach holds/90terminal commands；第六不可达零推进。恢复运动、实际contact和fair baseline未在此runner资格化。内部elapsed与外部complete_wall_s分列，101次完整调用1个50ms错期，1s开发门不等于实时/WCET。

regression.py按本RUN22门配置与旧qualified只读库执行；全部可写原replay/preflight/full-duration输出在本RUN/regression。实际原预检6/6、原ROLL/HEAVE replay exit0、22/22 CTest及65 GTest含legacy1，原A-CP失败断言保持。package_required_tasks.py audit沿safe_package_audit.json，只测试33纯C++targets；build/test/results真实565 GTest+33 wrapper=598无错误/失败/skipped。该script包含source /opt/ros/humble/setup.bash和消息workspace、--symlink-install、-DCMAKE_EXPORT_COMPILE_COMMANDS=ON以及完整隔离build/install/log/OsqpEigen/osqp/px4_msgs路径；不执行未授权的launch/SITL/飞行测试。公开header安装SHA与源码一致，既有unused parameter警告保留。初次非symlink包级565/33也保留，不重复算新样本。

复现原回归时复制本RUN regression.py/package_required_tasks.py/evidence.py到新RUN并按实际argv更改run初始化及allowlist，不能原名覆盖历史文件。ROOT/ACADOS_PREFIX/qualified库沿§18命令相对当前checkout，不把本机绝对路径硬编码进算法；完整执行参数、退出码、env和版本见process/result/log/actual_facts_final。最终13文件白名单、11历史树与范围外dirty/index/HEAD/branch保护PASS；source/artifact manifests及qualification_decision只记录本轮实际离线范围。详见[本轮报告](../results/CONTACT_WINDOW_TASK_VALIDATION.md)。

## 19. 多机会与有限等待离线实验（编码前构建契约）

理论和冻结判据见[CONTACT_WINDOW_OFFLINE_PROTOCOL](../reference/CONTACT_WINDOW_OFFLINE_PROTOCOL.md)。沿§18全部依赖、system Python/NumPy和原只读qualified landing库，无新增依赖或production登记。仅新增同standalone的protocol GTest与独立JSON参考；已有入口保持。

```bash
ROOT="$PWD"
RUN="$ROOT/build/contact_window_protocol_reproduce"
ACADOS_PREFIX="$ROOT/build/terminal_nmpc_readiness_20260918/deps/acados"
LANDING="$ROOT/build/terminal_nmpc_curvature_guard_qualification_20261011/shared/generated/landing"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export LD_LIBRARY_PATH="$ACADOS_PREFIX/lib:$LD_LIBRARY_PATH"
cmake -S src/aruco_precision_landing_cpp/test/contact_window_offline -B "$RUN/standalone" \
  -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DACADOS_PREFIX="$ACADOS_PREFIX" -DTERMINAL_LANDING_DIR="$LANDING"
cmake --build "$RUN/standalone" -j2
ctest --test-dir "$RUN/standalone" --output-on-failure --output-junit "$RUN/ctest.xml" -j1
```

RUN必须新且不存在；protocol_cases与cases各独占，不覆盖历史。预期protocol原request/result/source/actual trace、protocol_reference.json、XML与原10入口；验收以真实运行结果为准，不提前宣称PASS。原NMPC22与AGENTS symlink安装/33纯C++回归复用上一RUN脚本仅更改新run输出；保存完整argv/env/退出码。禁止run launch/SITL、在线接管或接触，不stage/commit/push。恢复检查点运动不等于切换空窗或完整联合恢复已验；真实H0。

### 19.1 当前源码实际收口与证据索引

CONTACT_WINDOW_MULTI_OPPORTUNITY_OFFLINE_PROTOCOL_VERIFIED，当前源码空目录 build/contact_window_protocol_20261011/standalone_final configure/build/suite exit0；新7 GTest、完整12 CTest（200 GTest+3 Python）真实通过。protocol_reference.json独立核对10确定性episode、1,680实际小步/112terminal u0/20独立恢复及1,096候选状态。原五scene完整多T；EMPTY/OMITTED有限WAIT、manual/OOD/固定T耗尽5stop事件0command/0advance。post-feedback恢复1s上升88.122mm，1000.2→1000.22切换空窗未模型化；contact-inside/outside/landing字段null，不写作触地成功。

首轮新2/7和suite exit8/exporter独占拒绝证据保留，修正新helper后standalone_export完整12门PASS；随后仅补真实missed coverage/owner transitions，预登记audit_completion_contract并全新standalone_final完整12门PASS。各原request/result/source/actual JSON与trace独占，不能重用filled protocol_cases/cases。最终完整API max52.576ms/1个50ms miss，此前56.582ms miss也保留，原1s门未放宽。

本RUN regression.py复用既有原22门config、原ROLL/HEAVE只读输入、pinned venv/qualified库；预检6/6、两个qualified replay exit0、22/22 CTest实际通过。package_required_tasks.py含audit/build/test/results，source ROS+消息workspace、--symlink-install及compile_commands/隔离build/install/log/OsqpEigen/osqp/px4_msgs路径；实际纯C++565/33（原始598）无failure/error/skipped。原unused parameter warning保留。无新增依赖/production构建修改，测试controller仅匿名test helper未安装。

复制regression.py/package_required_tasks.py/evidence.py到新的RUN时仅改run输出初始化和保护allowlist，输入/库仍只读；完整argv/env/exit/log与XML见actual_facts_final。10文件白名单、12历史树与范围外dirty/index/HEAD保护PASS。理论、[报告](../results/CONTACT_WINDOW_OFFLINE_PROTOCOL_VALIDATION.md)、SYSTEM §14.9/NEXT §10/两README已同步；runtime/formal=false、真实H0、全部禁令保持。


## 20. PX4原生控制内核的ROS-free执行适配（编码前冻结）

先读[输入输出、公式与验收](../reference/CONTACT_NATIVE_EXECUTION.md)。新target仅在test/contact_native_offline，production CMake不改。PX4源码只读、HEAD固定2ba5840a19ab00f92ce66ee5c09060745d3c6725；取默认YAML不是历史冻结运行参数。依赖原GCC11.4/CMake3.22/GTest1.11/Eigen3.4/Python3.10，以及原PX4生成器empy3.3.4、pyros-genmsg0.5.8、PyYAML5.4.1；已有系统依赖不升级。缺失时先用独立venv并安装 `python -m pip install empy==3.3.4 pyros-genmsg==0.5.8 PyYAML==5.4.1`，记录真实安装/版本；当前运行使用/usr/bin/python3已有相同依赖。PX4源不从网络变更，离线本地指定路径；包含原BSD版权的native文件直接编译，不复制修改。

CMake调用generate_native_headers.py执行同PX4原msg生成器，只生成三个DTO到新build/uORB/topics、从YAML提取实际默认参数和出处；输入/输出SHA匹配才能在CMake重配置时验证复用，生成显式host px4_boardconfig.h只定义POSIX和rootpath，不使用现有SITL缓存，无算法替代或uORB publisher。依赖include=PX4 src、src/lib、matrix/matrix、platforms/common/include及platforms/common；同源码src/include/visibility.h强制包含。新wrapper NativePositionRateAdapter、GTest和独立Python，连续plant复用只读原独立plant；其physical mapping29.43与旧task30分开登记。

```bash
export ROOT="$PWD"
export PX4_SOURCE="/path/to/PX4-Autopilot" # 本地源码，校验HEAD及source hashes
export RUN="$ROOT/build/contact_native_execution_reproduction" # 新且不存在
mkdir "$RUN"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cmake -S "$ROOT/src/aruco_precision_landing_cpp/test/contact_native_offline" \
 -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
 -DPX4_SOURCE="$PX4_SOURCE" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$RUN/standalone" -j2
ctest --test-dir "$RUN/standalone" --output-on-failure --output-junit "$RUN/ctest.xml" -j1
```

预期native_default_parameters.hpp/json、三个uORB headers、compile_commands、actual cases/trace/XML、native_reference.json和native_float_reference.json；cases独占，必须新build目录复现。原contact-window12门复制指南§19命令，仅新的输出目录；原NMPC regression及AGENTS包级§19.1同样新目录，33纯C++selector经审计不跑launch/SITL。每步保存argv/environment/exit/log、toolchain、SHA和保护快照。模块passed仅为软件数学及known-synthetic ideal执行域，不替代真实PX4或三冻结基线比较。

### 20.1 实际仓库复现与保留失败

原/tmp/contact_native_execution_20261011证据和审批403失败只读保留；审批恢复后原补丁已应用实际仓库，未stage/commit/push。当前RUN为build/contact_native_execution_20261011：standalone_repository从空目录configure/build exit0，重现9/9 GTest和原double门FAIL；standalone_float再从空目录configure/build exit0，9/9 GTest及float32独立参考334条PASS/max2.384185791e-7，原double门23条FAIL/max2.314115334e-4，完整CTest2/3、exit8。沿用上述正常仓库命令可以复现，无需临时源的PACKAGE_ROOT覆盖。四段完整2s/160区间/1,600步plant重放通过原1e-10门。原输入/阈值/失败保留，模块整体未qualified；原12/22及AGENTS包级回归与保护结果见[报告](../results/CONTACT_NATIVE_EXECUTION_VALIDATION.md)。未记录真实native采用或WCET，不把dt50ms当硬实时门。

### 20.2 同输入独立float32参考（编码前）

复用§20已有依赖，无新增依赖或PX4源码修改；新增test_native_float_reference.py及独立CTest入口，原native_execution_reference_py double门保持。输入是同cases全部334行，float32原scalar顺序/reciprocal乘法重算且预算5e-5，原1e-10 plant门不变。先用当前repository source全新standalone_repository复现FAIL，再新standalone_float运行完整3个入口；预期原double门仍FAIL，不能把float门通过称全部CTest通过。native生成器已核对source/headers SHA，重配置输入/输出一致才复用；修改必须新目录。保存original source manifest、所有argv/env/exit/log、oracle/actual差异及保护检查。


## 21. 冻结源码基线的ROS-free设定点与参考点桥接（编码前）

先读[理论/输入输出/假设/验收](../reference/CONTACT_FROZEN_BASELINE_BRIDGE.md)。leaf为test/contact_baseline_offline，production node/CMake不接入桥接。复用§20 native内核/header生成、Python3.10.12/NumPy1.21.5/PyYAML5.4.1、Eigen3.4/GTest1.11/GCC11.4/CMake3.22；另复用已有osqp1.0.0/OsqpEigen0.11.2固定前缀，来源与安装命令见本指南§2。不得系统升级或重新调参。完整相关参数由当前YAML与原combined_s1 PIRMPC manifest生成frozen_source_profiles.hpp/json，来源SHA/有效值登记；没有Bag读入或held-out scoring。

```bash
export ROOT="$PWD"
export PX4_SOURCE="/path/to/PX4-Autopilot"
export OSQP_PREFIX="/path/to/osqp-1.0.0-osqpeigen-0.11.2"
export RUN="$ROOT/build/contact_baseline_bridge_reproduction" # 必须新目录
mkdir "$RUN"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export LD_LIBRARY_PATH="$OSQP_PREFIX/lib:${LD_LIBRARY_PATH:-}"
cmake -S "$ROOT/src/aruco_precision_landing_cpp/test/contact_baseline_offline"  -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON  -DPX4_SOURCE="$PX4_SOURCE" -DPython3_EXECUTABLE=/usr/bin/python3  -DOsqpEigen_DIR="$OSQP_PREFIX/lib/cmake/OsqpEigen" -Dosqp_DIR="$OSQP_PREFIX/lib/cmake/osqp"
cmake --build "$RUN/standalone" -j2
ctest --test-dir "$RUN/standalone" --output-on-failure --output-junit "$RUN/ctest.xml" -j1
```

预期三个source-profile有效参数JSON/header、compile_commands、bridge_cases完整15×2s actual/native/point/COM/phase/constraints/耗时记录、独立reference和原相关math XML。native作为只读子leaf同时运行原9GTest及两个独立参考；原double门仍FAIL、完整CTest预期非零，不能把新bridge通过称整体native参考通过。记录每个入口真实退出码；独占输出要求重新测必须新目录。生成器只在输入/output内容SHA一致时接受CMake复用。

原window12和NMPC22/预检/ROLL/HEAVE、AGENTS安全包级沿§19–20复制编排到本轮唯一RUN，不复用旧输出；pure-C++ selectors排除launch/node/SITL。coordinate math新测试自动由原包target编译，桥接不进入production，冻结baseline源/参数/native/原334失败输入不改。报告分别保留same-input adapter、ideal ZOH执行、原double差异及真实未验项。

### 21.1 本轮实际构建、失败保留及直接独立参考

当前RUN build/contact_baseline_bridge_20261011，空standalone_initial和空standalone_final configure/build均exit0；后者math六入口106 PASS、native9与float334 PASS、bridge7/8。新真实infeasible→reset后的fresh首命令一致性1e-9门FAIL，独立原类同序列复现相同差异；原native double门仍FAIL，完整CTest8/11、2 FAIL/1依赖Not Run、exit8。初次dt oracle错误已保留source/log/.025输入并按直接原类行为修正。不得添加WILL_FAIL、放宽门或删除原输入；整体acceptance=false。

由于fixture失败，正常bridge Python CTest Not Run；可对已生成全部actual 15段输出独立直接执行下列命令，必须给新且不存在的output，不把这项PASS冒充整个CTest通过：

```bash
/usr/bin/python3 "$ROOT/src/aruco_precision_landing_cpp/test/contact_baseline_offline/test_baseline_bridge_reference.py" \
 --build "$RUN/standalone" \
 --native-reference "$ROOT/src/aruco_precision_landing_cpp/test/contact_native_offline/test_native_float_reference.py" \
 --output "$RUN/independent_bridge_cases.json"
```

实际initial/final直接Python两次exit0，各600点/native记录/6000步重放；原window12/NMPC22/预检6/ROLL/HEAVE及AGENTS source ROS/消息workspace、symlink-install/compile_commands包级571/33/raw604真实PASS。本RUN regression.py、window_regression.py及package_required_tasks.py保存完整编排/argv/env/exit/log/XML，新的RUN复制时仅改变输出目录，全部冻结输入/库只读。package audit只允33纯C++targets，不运行launch/SITL；旧unused warning保留。16白名单/14历史树/compiled dependency/source/artifact SHA见actual_facts与protection_comparison_final；[报告](../results/CONTACT_FROZEN_BASELINE_BRIDGE_VALIDATION.md)明确冷实例FAIL、double FAIL和50ms miss及任务/接触未验边界。


## 22. 连续离线恢复空窗、原生恢复及再规划（编码前）

先读[合同和定量验收](../reference/CONTACT_RECOVERY_HANDOVER.md)。新leaf test/contact_recovery_offline组合原window/native只读leaf，另链接已有central coordinate_transform；不新增依赖/production参数/安装target。复用§19–21已登记GCC11.4、CMake3.22、Eigen3.4、GTest1.11、Python3.10/NumPy1.21.5、PX4默认头生成依赖及pinned acados/qualified库。原native double CTest仍FAIL，正常全集返回非零；单独报告新协议与原FAIL。

```bash
export ROOT="$PWD"
export RUN="$ROOT/build/contact_recovery_handover_reproduction" # 新且不存在
export PX4_SOURCE="/path/to/PX4-Autopilot" # 原HEAD 2ba5840a19
export ACADOS_PREFIX="$ROOT/build/terminal_nmpc_readiness_20260918/deps/acados"
export TERMINAL_LANDING_DIR="$ROOT/build/terminal_nmpc_curvature_guard_qualification_20261011/shared/generated/landing"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export LD_LIBRARY_PATH="$ACADOS_PREFIX/lib:${LD_LIBRARY_PATH:-}"
cmake -S "$ROOT/src/aruco_precision_landing_cpp/test/contact_recovery_offline" -B "$RUN/standalone" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$PX4_SOURCE" -DACADOS_PREFIX="$ACADOS_PREFIX" -DTERMINAL_LANDING_DIR="$TERMINAL_LANDING_DIR"
cmake --build "$RUN/standalone" -j2
ctest --test-dir "$RUN/standalone" --output-on-failure --output-junit "$RUN/ctest.xml" -j1
```

预期recovery_cases中的ledger/模式/故障/每小步actual约束/source/request/result、summary及independent_recovery_reference.json；独占输出，重跑必须新目录。若GTest失败导致Python fixture Not Run，仍直接执行新Python --build "$RUN/standalone" --output "$RUN/independent_direct.json"独立评价保存反例，不计完整CTest通过。原NMPC及安全包级沿§19原命令复制到新RUN；source ROS/消息workspace、symlink-install和compile_commands，selector只跑经audit的纯C++33 targets，不启动launch/飞行。完整配置/argv/env/exit/log、源与编译依赖/历史保护SHA随RUN归档。

### 22.1 实际复验与保留重新COMMIT失败

本RUN standalone_final从空目录完整配置/构建/17 CTest，14 PASS/2 FAIL/1依赖NotRun、exit8；native原double FAIL和新增重新COMMIT EXPECT_GT门FAIL均保留。最后仅增加实际attempt状态/原因ledger，在空standalone_ledger构建--target contact_recovery_handover_test、ctest -R '^contact_recovery_'：4/5 GTest、Python fixture NotRun、exit8，独立直接Python --build该目录/--output新JSON exit0。该独立PASS仅为完整1.45s实际trajectory/math/lineage，recommit_acceptance_pass=false。原NMPC22/预检6/固定ROLL/冻结HEAVE及source ROS/消息workspace、隔离symlink/compile_commands纯C++571/33/raw604实际PASS，完整argv/env/exit/log/XML在RUN。现有软件门未放宽；当前具体阻塞是新generation的10个数值成功候选被完整robust coverage拒绝，下一实现须在同原输入上给原path/terminal门留足误差余量。真实H0/PX4采用/接口/触地未验，禁令保持。
## 23. 顺序候选余量预留：编码前构建合同

理论见[CONTACT_CANDIDATE_RESERVATION](../reference/CONTACT_CANDIDATE_RESERVATION.md)。无新依赖：复用GCC11/C++17、Eigen3.4、GTest1.11、Python3.10/NumPy1.21及已冻结acados/CasADi依赖和qualified landing库。新leaf为`test/contact_reservation_offline`；开关`CONTACT_CANDIDATE_RESERVATION=ON`只用于独立standalone编译，不改变production。生成模型、库及原固定失败输入只读。

```bash
repo="$PWD"
run="$repo/build/contact_candidate_reservation_20261012"
acados="$repo/build/terminal_nmpc_readiness_20260918/deps/acados"
landing="$repo/build/terminal_nmpc_curvature_guard_qualification_20261011/shared/generated/landing"
cmake -S src/aruco_precision_landing_cpp/test/contact_reservation_offline \
  -B "$run/standalone_release" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DACADOS_PREFIX="$acados" -DTERMINAL_LANDING_DIR="$landing" \
  -DPX4_SOURCE="$HOME/PX4-Autopilot" -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DFROZEN_RECOVERY_CASES="$repo/build/contact_recovery_handover_20261011/standalone_ledger/recovery_cases"
cmake --build "$run/standalone_release" -j2
ctest --test-dir "$run/standalone_release" --output-on-failure \
  -R "^contact_(candidate_reservation_test|reservation_reference_py)$" \
  --output-junit "$run/reservation_release.xml" -j1
```

新测试输出拒绝覆盖；重跑必须新空目录。验收：原10个失败请求身份不变且完整Bound；独立公式差≤原1e-9+2e-12数值门；连续恢复真正重新COMMIT、采用及实际路径通过；原全部相关回归和纯C++包回归通过。保留真实命令/env/退出码/日志/配置/source/dependency SHA与历史保护索引。原native double和其他未修复失败如实列出，不能用局部PASS宣布GOAL完成。此段先于代码建立，实际结果另在结果报告记录。


### 23.1 实际构建与分层验收

实际空目录standalone_release按上述命令构建：新19/19 GTest、2/2 CTest，独立参考包含actual pi/lam=0检查，exit0；多次solver/backend耗时累加断言通过。新target自动设置CONTACT_RESERVATION_TEST_INPUT，仅显式启用其输入策略；输入默认false，旧目标不改。原依赖另运行：

```bash
ctest --test-dir "$run/standalone_release" --output-on-failure \
  -E '^contact_(candidate_reservation_test|reservation_reference_py)$' \
  --output-junit "$run/release_dependencies.xml" -j1
```

该保留失败套件预期exit8：14 PASS/2 FAIL/1 NotRun（原名义恢复、native double及其依赖）；不能宣称全CTest通过。原window12/200通过，原NMPC新隔离regression_current为22/22，固定ROLL/HEAVE及preflight6/6通过。包构建/纯CPP测试/结果571/33、raw604均通过；完整命令/env在本RUN的*.result.json和*.process.json，包依赖/setup见§5与package_required_tasks.py。最终测试源SHA/编译依赖/产物/保护清单及所有早期失败保留，详细指标见[报告](../results/CONTACT_CANDIDATE_RESERVATION_VALIDATION.md)。预留不是全域robust证明；最后仍用原coverage。默认GN/guard OFF和所有运行禁令不变。

## 24. 五场景完整连续恢复：编码前构建合同

先读[CONTACT_RECOVERY_SCENES](../reference/CONTACT_RECOVERY_SCENES.md)。复用§23全部固定依赖/acados库/PX4只读host内核，无新依赖；新leaf仅参数化原连续测试，并独立评价。原STATIC协议、冻结基线和默认production配置不改。

```bash
repo="$PWD"
run="$repo/build/contact_recovery_scenes_reproduction" # 证据根须新目录
build_dir="/tmp/contact_recovery_scenes_reproduction" # 独立新空构建目录
mkdir "$run"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cmake -S src/aruco_precision_landing_cpp/test/contact_recovery_scenes_offline \
  -B "$build_dir" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DACADOS_PREFIX="$repo/build/terminal_nmpc_readiness_20260918/deps/acados" \
  -DTERMINAL_LANDING_DIR="$repo/build/terminal_nmpc_curvature_guard_qualification_20261011/shared/generated/landing" \
  -DPX4_SOURCE="$HOME/PX4-Autopilot" -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DFROZEN_TRANSLATION_CASES="$repo/build/contact_recovery_scenes_20261012/standalone_fixed/scenes_cases/1" \
  -DFROZEN_RECOVERY_CASES="$repo/build/contact_recovery_handover_20261011/standalone_ledger/recovery_cases"
cmake --build "$build_dir" --target contact_recovery_scenes_test -j2
ctest --test-dir "$build_dir" -R '^contact_recovery_scenes_' \
  --output-on-failure --output-junit "$run/release.xml" -j1
```

预期五正例全时段与原INFEASIBLE拒绝/恢复超时、逐场景ledger/summary及独立参考；独占证据不覆盖，重跑须新build目录。fixture若失败使Python NotRun，另用新输出执行独立脚本，数学检查通过不计完整场景验收通过。配置/argv/env/exit/log/SHA与source/compiled依赖/保护清单归档。原window12/NMPC22/preflight6/ROLL/HEAVE及经审计包级纯C++571/33仍按§23隔离命令执行；原名义恢复和native double失败保留。compute/adoption延迟、真实接口/接触和公平baseline完整比较另行未验收。

首轮TRANSLATION原失败已冻结；补充的显式增量策略仍保持eta/4次预算及原全部门。配置显式传入`-DFROZEN_TRANSLATION_CASES="$repo/build/contact_recovery_scenes_20261012/standalone_fixed/scenes_cases/1"`，用该不变source/request生成重放fixture；不从修复后的轨迹替换失败输入。每次构建的新目录重新生成同字节header。原策略默认false，旧19/2及原公式门继续按原profile运行。

实际最终从空/tmp/contact_recovery_scenes_release_20261012严格按上述同配置/target构建，8/8 GTest与2/2 CTest通过；完整原profile另在standalone_increment运行，19入口16 PASS/2 FAIL/1 NotRun/exit8。原NMPC22/预检6/ROLL/HEAVE及包571/33/raw604通过，详细source/依赖/命令/原失败与末端指标见[报告](../results/CONTACT_RECOVERY_SCENES_VALIDATION.md)。raw证据复制回本RUN external_release_evidence，外部构建也有逐文件manifest；重现须重新选新build/output目录，不能覆盖封存cases。
## 25. 已采用控制的单周期延迟前缀（编码前构建合同）

理论为[CONTACT_DELAY_PREFIX](../reference/CONTACT_DELAY_PREFIX.md)。本节先冻结实现/验收方法；只有实际测试报告确认才算通过。C++17/GCC11.4/CMake3.22.1/Eigen3.4/GTest1.11、Python3.10/NumPy1.21.5与既有pinned acados依赖/安装方式沿用前文，不新增依赖。仅独立offline target链接原只读qualified landing库；生产配置不启用延迟或reservation。数据流：当前source/estimate+已采用previous→原rollout前缀→原source的N19后缀→同T实际solve/binder；无命令/plant。

在仓库根定义TASK_ROOT=$(pwd)，ACADOS_SOURCE_DIR使用原readiness依赖，TERMINAL_LANDING_DIR使用原curvature qualification的shared/generated/landing；检查原库SHA及原ROLL/HEAVE文件后执行：

```bash
TASK_ROOT=$(pwd)
export ACADOS_SOURCE_DIR="$TASK_ROOT/build/terminal_nmpc_readiness_20260918/deps/acados"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${LD_LIBRARY_PATH:-}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cmake -S "$TASK_ROOT/src/aruco_precision_landing_cpp/test/contact_delay_offline" \
  -B /tmp/contact_delay_prefix_release_20261012 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DACADOS_PREFIX="$ACADOS_SOURCE_DIR" \
  -DTERMINAL_LANDING_DIR="$TASK_ROOT/build/terminal_nmpc_curvature_guard_qualification_20261011/shared/generated/landing" \
  -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build /tmp/contact_delay_prefix_release_20261012 --target contact_delay_prefix_test -j2
ctest --test-dir /tmp/contact_delay_prefix_release_20261012 \
  -R '^contact_delay_(prefix_test|prefix_reference_py)$' --output-on-failure -j1
```

预期产物：contact_delay_prefix_test、cases内原source/未来request/result/前缀trace JSON、GTest XML及independent_delay.json。复现须使用新空目录与唯一cases文件，禁止覆盖旧证据。量化门逐项见理论：原1e−10均值/Decimal严格球、身份精确、五N19实际原门、拒绝无payload、零命令/plant。完成后执行原五场景/策略/window/NMPC及经审计包级纯C++回归；保留原失败和50ms deadline统计，不将模块成功称带延迟任务或PX4资格。

### 25.1 实际隔离构建与边界

上述最小依赖构建在空/tmp/contact_delay_prefix_release_20261012完成：10/10 GTest、2/2 CTest exit0，独立55前缀/550步/5,500联合端点/19个N1..19时间选择通过。五原scene N19同T真实candidate通过原门，原packet/coarse/source metadata不重生成；最大RK4及解析差均1.110e-16。原zero-delay五段1.95s实际trajectory/native字节相同，原NMPC22/preflight6/固定ROLL/冻结HEAVE、原reservation19/独立2及window12/200通过，包571/33/raw604通过。完整旧profile仍16 PASS/2 FAIL/1 NotRun、exit8；原恢复/native double/reset/A-CP及实时失败不删除。

全部命令/environment/退出/raw证据与source保护在build/contact_delay_prefix_20261012。首轮错用readiness Python缺PyYAML，继承恢复构建又缺PX4_SOURCE，两次配置exit1保留；本模块最终直接链接contact_terminal_math，使用已有/usr/bin/python3，不再引入不需要的native/PX4生成依赖。回归wrapper首次迁移到/tmp后遗留旧exe路径导致启动失败（无child/solver）；修正启动路径后原回归实际通过，失败launch日志/源保留。

source age严格沿用原0.05s门；已有source age加一周期超门则拒绝。新未来输入尚未接入pending/receipt/任务owner，不执行旧控制50ms或新控制、不推进plant；不能宣称完整非零延迟闭环、当前控制权/反馈资格或50ms WCET。原20ms恢复空窗授权与本模块的数值预测区分，禁令保持。raw_evidence.tar.gz按archive_manifest.json保存/tmp结果、XML、配置、日志与生成头，解包至空目录；完整external/compiled dependency manifest及final_source保存复现身份。[本轮报告](../results/CONTACT_DELAY_PREFIX_VALIDATION.md)列出实际结果与剩余接入工作。

## 26. 单周期 delayed dispatch 完整时段：编码前合同

先读[理论](../reference/CONTACT_DELAYED_DISPATCH.md)。无新依赖，沿§25固定 GCC/CMake/C++17/Eigen/GTest/system Python/NumPy/acados/只读 landing 库。test/contact_dispatch_offline 复用原 contact_window_math、prefix、binder/owner 与独立 continuous plant；production 不链接/启动新执行入口。

```bash
TASK_ROOT=$(pwd)
export ACADOS_SOURCE_DIR="$TASK_ROOT/build/terminal_nmpc_readiness_20260918/deps/acados"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${LD_LIBRARY_PATH:-}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FROZEN_DELAY_CASES=/tmp/contact_delayed_dispatch_audit_cases_20261012 # 原4失败request/source只读
cmake -S src/aruco_precision_landing_cpp/test/contact_dispatch_offline \
  -B /tmp/contact_delayed_dispatch_cold_release_20261012 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DFROZEN_DELAY_CASES="$FROZEN_DELAY_CASES" \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DACADOS_PREFIX="$ACADOS_SOURCE_DIR" \
  -DTERMINAL_LANDING_DIR="$TASK_ROOT/build/terminal_nmpc_curvature_guard_qualification_20261011/shared/generated/landing"
cmake --build /tmp/contact_delayed_dispatch_cold_release_20261012 --target contact_delayed_dispatch_test -j2
ctest --test-dir /tmp/contact_delayed_dispatch_cold_release_20261012 \
  -R '^contact_delayed_dispatch' --output-on-failure -j1
```

重现须新空 build/cases/output。完整命令/环境/退出/log、原请求/source、每个5ms实际步骤、descriptor/receipt/采用缓存、XML/summary及独立报告归档。仓库 /home 空间紧张，本轮新 raw 证据放 /var/tmp/contact_delayed_dispatch_evidence_20261012，仓库 RUN 保留绝对存储索引、成员SHA、源码/compiled dependency、保护与命令清单；不删除或移动历史证据。默认没有额外授权流程。验收门为理论中的完整五原场景/异常反馈、旧软件回归和独立数值门，具体实际结果只由结果报告确定。

§26追加：原四失败请求/source冻结在 /tmp/contact_delayed_dispatch_audit_cases_20261012，生成只读数据header后以 -DFROZEN_DELAY_CASES 指向该目录；新 prefix-offset1 每请求 cold，零默认域不变。构建/原全部回归/原失败和四个同输入实际求解与独立JSON身份检查是新增验收门。

### 26.1 实际空目录验收与raw恢复

最终空/tmp/contact_delayed_dispatch_cold_release_20261012按上述配置完成11/11 GTest、2/2 CTest，1000 actual小步/85独立采用；四冻结原失败future request逐值相同且实际cold Bound，原offset0默认未改。原前缀10/2、zero五场景8/2及10输出字节一致、原窗口12/200、reservation19/2、NMPC22/预检6/ROLL/HEAVE和包571/33/raw604通过。完整原链21入口18 PASS/2 FAIL/1NotRun/exit8，原失败全部保留。详细耗时/字段/范围见[报告](../results/CONTACT_DELAYED_DISPATCH_VALIDATION.md)。

archive_manifest.json记录raw归档绝对路径/SHA及每个成员。解包至新的空目录：tar -xzf该路径 -C新目录，设置FROZEN_DELAY_CASES=新目录/warm_request_audit；该目录含四原请求/result、原source及Tc事件，configure通过已有Python生成frozen_delays.hpp，不需要PX4/native新依赖。原库/acados版本与安装沿§25。复現必须另选空build/输出目录，不能重跑封存cases。原运行脚本/argv/env/退出及源码/dependency在RUN。20ms空窗授权不扩展真实运行，软件exact50ms不证明异步/实机采用、碰撞或WCET。

## 27. 多机会 delayed recovery：编码前构建和验收

先读[多机会合同](../reference/CONTACT_OPPORTUNITY_RECOVERY.md)。新 target 仅实验接线，复用原 task/prefix/binder/native/coordinate_transform 和独立 continuous plant，不修改生产模块。依赖、安装方式和版本沿§26及原 native 节：新增 PX4_SOURCE 指向只读已登记2ba5840a19ab源码，system Python3.10/NumPy1.21.5/PyYAML5.4.1；不启动 PX4。当前源码给出的候选时间带不等于在线预测机会生成器。

```bash
TASK_ROOT=$(pwd)
export ACADOS_SOURCE_DIR="$TASK_ROOT/build/terminal_nmpc_readiness_20260918/deps/acados"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${LD_LIBRARY_PATH:-}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cmake -S src/aruco_precision_landing_cpp/test/contact_opportunity_offline \
  -B /tmp/contact_opportunity_recovery_release_20261012 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DPX4_SOURCE="$(realpath ../PX4-Autopilot)" -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DFROZEN_OPPORTUNITY_CASES=/var/tmp/contact_opportunity_recovery_evidence_20261012/frozen_cases \
  -DACADOS_PREFIX="$ACADOS_SOURCE_DIR" \
  -DTERMINAL_LANDING_DIR="$TASK_ROOT/build/terminal_nmpc_curvature_guard_qualification_20261011/shared/generated/landing"
cmake --build /tmp/contact_opportunity_recovery_release_20261012 --target contact_opportunity_recovery_test -j2
ctest --test-dir /tmp/contact_opportunity_recovery_release_20261012 \
  -R '^contact_opportunity_' --output-on-failure -j1
```

必须使用新的空 build/cases/output，禁止覆盖旧证据。产物为 GTest XML、原 source / 完整 requests / solve results、连续 trajectory、receipt/adoption/native CSV、summary 及 independent_opportunity.json。验收依上文五完整正例和三负例，独立参考不调用被测库或测试二进制；保存 argv/env/exit/log/配置/source/compiled-dependency SHA。新大 raw 放 /var/tmp/contact_opportunity_recovery_evidence_20261012；仓库 RUN 只保存索引/源码/清单/报告，保护所有历史 dirty 与冻结基线。完成后运行相关纯软件回归和经审计包测试；不因预期原失败改旧测试。

§27补充：FROZEN_OPPORTUNITY_CASES指向原五 cold 失败与 donor 的只读原cases，Python只生成数值fixture。显式 use_delayed_validated_history 仅本proposed实验true，默认false沿原cold；不新增依赖/参数文件/生成库。五条同输入actual donor/continuation、原HEAVE29同输入、clean-dual/移位初值、reset/失败清history及旧回归列为新增验收门。显式同请求收紧采用FIXED_STEP alpha=1，原默认及首次/相邻仍MERIT；Hessian、库、模型、门和maxiter不变。

### 27.1 最终空目录实际验收和归档复现

上述release目录按文档配置与依赖完成12/12 GTest、2/2 CTest exit0，原五scene各1.9s、1,985实际区间、85 terminal+85 native，独立最大1.944e-11；所有门保持。原default delay11/2、prefix10/2、zero五scene8/2且10输出SHA同前证据、reservation19/2/window12/200、NMPC22/preflight6/ROLL/HEAVE和包571/33/raw604通过；完整原21入口18PASS/2FAIL/1NotRun/exit8，不改预期。实际计时/各指标及保留失败见[报告](../results/CONTACT_OPPORTUNITY_RECOVERY_VALIDATION.md)。

archive_manifest.json给出raw_evidence.tar.gz的绝对路径/SHA/逐成员SHA。解包到新空目录，FROZEN_OPPORTUNITY_CASES=新目录/frozen_cases，再另选空build/cases/output；70原文件复制来源/SHA见frozen_input_manifest，configure只生成fixture，不替换失败数据。RUN包括phase源码、原失败和最终编译依赖；既有本机readiness安装/系统依赖沿前文，禁止未记录下载/运行控制器。首build在配置结束前cache不存在退出1保留，复现按文档严格等待各前置命令退出0。真实接口、校准、全域50ms/WCET和实际接触均未qualified。
## 28. 冻结基线垂直任务离线补充构建

先读 [任务合同](../reference/CONTACT_BASELINE_VERTICAL_TASK.md)。依赖沿 §27 和原 baseline bridge：GCC11.4/CMake3.22.1/C++17、Eigen3.4/GTest1.11、系统 Python3.10.12/NumPy1.21.5/PyYaml5.4.1、原 OSQP1.0.0/OsqpEigen0.11.2，以及只读 PX4 pin 2ba5840a19ab。无需新安装，OSQP 前缀采用原 bridge 文档已记录安装；acados 不参与新基线接线。PACKAGE_ROOT 指向当前有 SHA 记录的 workspace，而非假定仅 clone HEAD 包含全部 dirty/untracked 模块。

```bash
TASK_ROOT="$PWD"
TASK_BUILD=/tmp/contact_baseline_vertical_release_20261012
cmake -S "$TASK_ROOT/src/aruco_precision_landing_cpp/test/contact_baseline_vertical_offline" \
  -B "$TASK_BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$PX4_SOURCE" \
  -DCMAKE_PREFIX_PATH="$OSQP_PREFIX" \
  -DPIRMPC_PROFILE_MANIFEST="$TASK_ROOT/results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/manifest.json"
cmake --build "$TASK_BUILD" -j2
ctest --test-dir "$TASK_BUILD" --output-on-failure \
  -R '^frozen_baseline_vertical' --output-junit "$TASK_BUILD/vertical.xml"
```

PX4_SOURCE/OSQP_PREFIX 按原 §21 baseline bridge 设置。使用不存在的 build/output 目录；测试拒绝覆盖旧证据。新任务输出在 vertical_cases，独立 Python 报告在 vertical_reference.json。完整原 bridge/native 回归使用同一新目录，原两个已冻结 FAIL 和依赖 NotRun 不应被抹去；新 vertical 子集通过不等于全 CTest 通过。新开发 flags 不改 YAML，不创建 publisher、不 Arm/切模式/接触。30s预算、.05/.005、原阈值和模型域停止语义见合同。


当前新8 GTest为7PASS/1原恢复重入安全FAIL；完整13 CTest为8PASS/3FAIL/2NotRun/exit8。原bridge reset/fresh、native double与新reentry门保留，因此fixture依赖Python不运行；原输入/门不能删除。另直接执行独立参考并使用新输出文件：

```bash
/usr/bin/python3 "$TASK_ROOT/src/aruco_precision_landing_cpp/test/contact_baseline_vertical_offline/test_vertical_task_reference.py" \
  --build "$TASK_BUILD" --output "$TASK_BUILD/independent_vertical_direct.json"
/usr/bin/python3 "$TASK_ROOT/src/aruco_precision_landing_cpp/test/contact_baseline_offline/test_baseline_bridge_reference.py" \
  --build "$TASK_BUILD/baseline" \
  --native-reference "$TASK_ROOT/src/aruco_precision_landing_cpp/test/contact_native_offline/test_native_float_reference.py" \
  --output "$TASK_BUILD/independent_bridge_direct.json"
```

实际空目录release构建/原全入口/两个direct参考及33纯CPP symlink colcon均已运行，详见[报告](../results/CONTACT_BASELINE_VERTICAL_TASK_VALIDATION.md)。direct数学PASS不撤销CTest安全FAIL；15片段在约16s外部模型边界停止，48,117实际步而非完整30s通过；landing_success=null，原150负path样本保留。源/依赖/失败/编译输入与archive逐成员SHA在RUN，phase快照与最终依赖分开，不覆盖历史输出。
## 29. 共同视觉后离线任务对照构建

先读[共同任务合同](../reference/CONTACT_COMMON_MISSION.md)。复用§28原native/OSQP源配置和§27 pinned acados/qualified landing库，系统Python/Eigen/GTest/工具链同前，无新安装。新leaf只编译测试，原库和节点不改。

```bash
TASK_ROOT="$PWD"
TASK_BUILD="$(mktemp -d /tmp/contact_common_mission.XXXXXX)"
cmake -S "$TASK_ROOT/src/aruco_precision_landing_cpp/test/contact_common_mission_offline" \
 -B "$TASK_BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
 -DPACKAGE_ROOT="$TASK_ROOT/src/aruco_precision_landing_cpp" \
 -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$PX4_SOURCE" \
 -DCMAKE_PREFIX_PATH="$OSQP_PREFIX" -DCONTACT_CANDIDATE_RESERVATION=ON \
 -DACADOS_PREFIX="$ACADOS_PREFIX" -DTERMINAL_LANDING_DIR="$TERMINAL_LANDING_DIR"
cmake --build "$TASK_BUILD" -j2
ctest --test-dir "$TASK_BUILD" --output-on-failure -R '^contact_common_mission' \
 --output-junit "$TASK_BUILD/common.xml"
```

参数路径沿§27/28只读pin；PACKAGE_ROOT显式传canonical绝对路径，避免旧生成器将不同路径拼写视为配置变更并拒绝已有profile文件。本轮先前缺少plant链接与profile路径冲突的build exit2保留，最终空目录corrected配置/build退出0；所有当前source/dependency SHA记入独立RUN，不能只clone HEAD重建dirty模块。cases使用新空输出，拒绝覆盖历史。共同源只创建一次，所有方法共享；控制/采用/actual/诊断各自写独立文件，独立checker不调用tested binary。完整原回归中的reset/reentry/native double和旧协议FAIL依旧保留，新的outcome记录不是删除失败门。30s预算和终止/模型域语义见合同；不启动任何ROS/PX4/Gazebo进程。

对已有48组只重放时，直接运行以下命令并使用新输出文件；不要再次运行生成cases的C++ fixture：

```bash
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 /usr/bin/python3 "$TASK_ROOT/src/aruco_precision_landing_cpp/test/contact_common_mission_offline/test_common_mission_reference.py" \
 --build "$TASK_BUILD" --output /tmp/common_mission_reference_new.json
```

输出PASS仅表示3600共同源和48组实际轨迹/采用/指标一致；控制结果、原回归FAIL、接触模型域和实时资格单列。完整period计时包含同步诊断快照序列化/写盘，window API、solver API及backend分别统计，不能将raw0或日志外耗时当作完整50ms通过。当前数据没有terminal采用或恢复执行，实际触地/成功率/false-safe仍不可测，impact-only消融尚欠。实际命令与结果以[本轮报告](../results/CONTACT_COMMON_MISSION_VALIDATION.md)及RUN命令日志为准。

## 30. 命令采用前只捕获诊断、任务后导出的共同任务验证

先读[理论与验收](../reference/CONTACT_COMMAND_BOUNDARY.md)。依赖与§29完全相同；独立空目录配置沿§29全部参数，额外显式传`-DCONTACT_COMMON_DEFER_TRACE_EXPORT=ON`。默认OFF原入口仍含同步导出，不修改上一轮完整周期FAIL。Release/compile_commands、canonical PACKAGE_ROOT、PX4只读头文件、OSQP/acados/qualified landing来源与版本同§27–29，无新依赖或ROS节点。

先运行common capture小测试，再在新的cases执行原48组fixture；独立checker需显式`--command-boundary`，检查原共同源字节、冻结基线实际输出以及新terminal/witness/恢复。命令50ms预算包括输入反馈/任务/owner/native和深复制，任务后序列化单独计时；不能用新边界重分类旧完整周期结果。具体命令、argv/env/退出码与source/dependency SHA写入build/contact_command_boundary_20261012。原相关回归FAIL、原NMPC22/ROLL/HEAVE/安全33纯C++包回归和新大raw归档都保留；不触发SITL或实机。

确认tick实际POSITION锚点模式还需`-DCONTACT_COMMON_REFRESH_HANDOVER_ANCHOR=ON`（依赖上述defer选项）；默认OFF保留第一deferred phase的timestamp-gap FAIL，原0.1s/20ms门不改。两项均仅此test target编译定义，原运行YAML及production不变。

```bash
# 沿§29配置原全部参数，并在新的TASK_BUILD额外传以下两项：
# -DCONTACT_COMMON_DEFER_TRACE_EXPORT=ON -DCONTACT_COMMON_REFRESH_HANDOVER_ANCHOR=ON
cmake --build "$TASK_BUILD" -j2
ctest --test-dir "$TASK_BUILD" -R '^contact_common_capture_test$' --output-on-failure
ctest --test-dir "$TASK_BUILD" -R '^contact_common_mission_test$' --output-on-failure
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 /usr/bin/python3 "$TASK_ROOT/src/aruco_precision_landing_cpp/test/contact_common_mission_offline/test_common_mission_reference.py" \
 --command-boundary --build "$TASK_BUILD" --prior-cases "$PRIOR_SHARED_CASES" \
 --output "$TASK_BUILD/independent_boundary.json"
```

PRIOR_SHARED_CASES为原48组只读cases，可从上一RUN archive恢复到新位置。每次实际fixture使用空cases，拒绝覆盖；独立数学重放与源字节比较分别标记。后续命令的previous control只能来自真实采用事件；先采样POSITION再冻结不会允许HANDOVER_REQUESTED后偷偷采用另一POSITION源。大型snapshot在任务退出后导出，但小事件和native CSV仍在timed边界内；候选witness须再关联实际ADOPT，文件名accepted不单独证明采用。

最终独立Release结果及完整argv/env/log见[报告](../results/CONTACT_COMMAND_BOUNDARY_VALIDATION.md)。新capture/48遍历fixture分别1PASS，default/first-deferred/final独立实际重放退出0，corrected/final111物理文件同字节；新50ms边界仍8超时，不是实时通过。原相关25入口20PASS/3FAIL/2NotRun、NMPC22/ROLL/HEAVE/包571/33保留并实际重跑；所有FAIL和source/dependency/raw SHA进入新RUN归档。首phase恢复首周期计时缺项保留原日志，final的迟到采用/首次恢复完整period另记，不补造旧耗时。

## 31. 同请求验证primal的独立收紧策略资格

先读[理论/输入输出/原门](../reference/CONTACT_VALIDATED_REFINEMENT.md)。依赖与§30相同，无新安装。新contact_refinement_offline standalone用Release/compile_commands、系统Python、CONTACT_CANDIDATE_RESERVATION=ON、原ACADOS_PREFIX/TERMINAL_LANDING_DIR；额外FROZEN_COMMON_CASES指向原command-boundary release只读cases。Python先核对并生成原HEAVE273–285的状态/previous/序号fixture，C++实际按原顺序求解，不注入外部candidate或失败迭代。原N8 MERIT raw2和新显式FIXED实测各自导出，独立Python检查源/原请求和candidate，不改门。

模块通过后，新共同任务空目录沿§30，另显式传`-DCONTACT_COMMON_FIXED_STEP_REFINEMENT=ON`；该选项默认OFF，仅设置新input flag，不修改任何原库/模型/迭代/容差。仍先capture单测、再原48fixture和独立command-boundary/source-byte检查；原FAIL、后续实际域失败及恢复28负样本不能删除。实际构建命令与结论、源/依赖/阶段SHA记入build/contact_validated_refinement_20261012，旧证据只读。

本轮复现的完整参数命令在RUN development_configure/common_configure/release_configure.result.json（Release/compile_commands/系统Python/旧pins/FROZEN_COMMON_CASES），未依赖手工安装新库。先`ctest -R '^contact_validated_refinement'`实际模块4 GTest/2 CTest；共享共同输入执行沿§30并加本节flag，再独立`--command-boundary --prior-cases`。模块cold/failure/reset独立参考通过；旧原N8 MERIT/默认策略、延迟多机会12/2、NMPC22/ROLL/HEAVE及包571/33都保留。原marker中ADOPTION_DEADLINE_REJECTED需按period_time与CONTROL_PERIOD合并，避免漏算迟到terminal；最终报告完整6miss，不是原误计2miss。全结果/CSV/日志/源/依赖/raw归档SHA见[本轮报告](../results/CONTACT_VALIDATED_REFINEMENT_VALIDATION.md)，不启动ROS/PX4/Gazebo或实机。

## 32. 显式nominal策略、连续恢复与一般机会的共同执行

2026-10-12，ROS-free synthetic development。[理论/I/O与验收](../reference/CONTACT_OFFLINE_CHAIN_EXECUTION.md)、[一般端点输入与优先级](../reference/CONTACT_GENERAL_OPPORTUNITY_INPUT.md)、[本轮实测](../results/CONTACT_OFFLINE_CHAIN_EXECUTION_VALIDATION.md)。先复现[六原请求](CONTACT_NOMINAL_FULL_STEP_BUILD.md)及[19恢复入口](../reference/CONTACT_SLEW_RECOVERY.md)；上游独立数据见[SYNTHETIC_OBSERVATION_PREDICTION_BUILD](SYNTHETIC_OBSERVATION_PREDICTION_BUILD.md)，独立objective/capture消融见[TERMINAL_IMPACT_ABLATION_BUILD](TERMINAL_IMPACT_ABLATION_BUILD.md)。依赖、安装与codegen仍沿本指南原pins/§1–11，不新增依赖，不重新调容差或修改冻结库。

所有大raw/build放新的/tmp或/var/tmp目录；不得覆盖旧cases。下面从仓库根运行，`ACADOS_PREFIX`为原pinned acados源码/库，`LANDING_DIR`为§11合格EXACT/PROJECT/cond0/curvature生成库，`OSQP_PREFIX`和`PX4_SOURCE`沿原冻结baseline桥接指南；四者必须先按原文档构建并核验SHA。`RAW`必须是全新目录。

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_common_mission_offline \
  -B "$RAW/fixed" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$PX4_SOURCE" \
  -DCMAKE_PREFIX_PATH="$OSQP_PREFIX" -DACADOS_PREFIX="$ACADOS_PREFIX" \
  -DTERMINAL_LANDING_DIR="$LANDING_DIR" -DCONTACT_CANDIDATE_RESERVATION=ON \
  -DCONTACT_COMMON_DEFER_TRACE_EXPORT=ON -DCONTACT_COMMON_REFRESH_HANDOVER_ANCHOR=ON \
  -DCONTACT_COMMON_FIXED_STEP_REFINEMENT=ON -DCONTACT_COMMON_FIXED_STEP_NOMINAL=ON \
  -DCONTACT_COMMON_SLEW_RECOVERY=ON
cmake --build "$RAW/fixed" --target contact_common_mission_test -j2
ctest --test-dir "$RAW/fixed" -R '^contact_common' --output-on-failure
```

默认所有新增选项OFF，节点/YAML/native/frozen baseline不变。保持上述相同参数分别在**另一个新目录**打开 `CONTACT_COMMON_GENERATE_OPPORTUNITIES=ON` 得到全20端点升序开发实验，再在第三新目录另开 `CONTACT_COMMON_LONGEST_HORIZON_FIRST=ON`；longest没有general时配置必须拒绝。保存全部stdout/stderr/argv/env/退出码，不能以GTest通过宣称控制通过；每组独立reference与failure/完整计时必须检查。主RUN完整精确argv保存在各`*.result.json`，环境在`*.process.json`，原6/42与所有新FAIL另存。时限统计包含采用前直接拒绝，P99已补齐。

同一原封存共同源做独立输入/执行重放：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_common_mission_offline/test_common_mission_reference.py \
  --build "$RAW/fixed" --output "$RAW/fixed_reference.json" \
  --command-boundary --slew-recovery --prior-cases "$PRIOR_COMMON_CASES"
# general/longest组另加 --general-opportunities，output使用新文件。
```

一般端点/边界/实际witness与当前window/owner模块复现：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_general_window_offline \
  -B "$RAW/general_module" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DACADOS_PREFIX="$ACADOS_PREFIX" \
  -DTERMINAL_LANDING_DIR="$LANDING_DIR" -DCONTACT_CANDIDATE_RESERVATION=ON
cmake --build "$RAW/general_module" --target contact_general_opportunity_test \
  contact_window_task_test runtime_control_ownership_state_machine_test \
  runtime_control_ownership_regression_test -j2
ctest --test-dir "$RAW/general_module" --output-on-failure \
  -R '^(contact_general_opportunity|contact_window_task_test|contact_window_trace_reference_py|runtime_control_ownership)'
```

原窗口protocol独立oracle现按k0短T拒绝/1001Bound、k1唯一pending重算1001Bound分别核验，后续source/request/N/sequence门不变。根/包说明、总览/计划已同步本轮实际边界。相关25/terminal22/预检6/delayed12/安全包33纯C++审计沿原精确入口，launch/flight/包Python排除；新longest后的当前core单独6/6验证，之前包回归只对应封存源码快照，不把旧PASS扩大为新树验收。

交付保存每组实际轨迹JSONL的COM p/v/q、u/previous、39/42、接触点误差/normal/tangent/J/E/separation、连续恢复几何界，native原请求CSV、采用/失败事件、每份solver请求/诊断/实际witness，以及48行末态CSV和method/failure/request SHA索引。所有异常/零采用/零时长/未提交trial单列。fixed新组0miss不覆盖升序24、longest15、原protocol1以及消融18个reported>50ms FAIL。统计校准UNQUALIFIED/H0，不交guard；实际touchdown=false，success/false-safe/反弹settle不可测，GOAL仍active。

## 33. 共同输入下的tracking/impact三臂对照

[理论](../reference/CONTACT_COMMON_IMPACT_ABLATION.md)/[实际结果](../results/CONTACT_COMMON_IMPACT_ABLATION_VALIDATION.md)。在三个独立新目录链接上一三臂preflight已通过的库，输入/物理/native/原门保持；`VARIANT`分别FULL、TRACKING_ONLY、IMPACT_CAPTURE_ONLY，`ABLATION_ROOT`为前次qualified封存根（其每臂generated为同名API库，必须独立process）。沿§32 pinned工具链/依赖/三原freeze输入，不能把其他FULL-only GTest oracle硬用在不同成本库而假PASS。

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_common_mission_offline \
  -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPX4_SOURCE="$PX4_SOURCE" \
  -DCMAKE_PREFIX_PATH="$OSQP_PREFIX" -DACADOS_PREFIX="$ACADOS_PREFIX" \
  -DTERMINAL_LANDING_DIR="$ABLATION_ROOT/$VARIANT/generated" \
  -DCONTACT_CANDIDATE_RESERVATION=ON -DCONTACT_COMMON_DEFER_TRACE_EXPORT=ON \
  -DCONTACT_COMMON_REFRESH_HANDOVER_ANCHOR=ON -DCONTACT_COMMON_FIXED_STEP_REFINEMENT=ON \
  -DCONTACT_COMMON_FIXED_STEP_NOMINAL=ON -DCONTACT_COMMON_SLEW_RECOVERY=ON \
  -DCONTACT_COMMON_GENERATE_OPPORTUNITIES=ON -DCONTACT_COMMON_LONGEST_HORIZON_FIRST=ON
cmake --build "$BUILD" --target contact_common_mission_test -j3
ctest --test-dir "$BUILD" -R '^contact_common_(capture|mission)_test$' --output-on-failure
python3 src/aruco_precision_landing_cpp/test/contact_common_mission_offline/test_common_mission_reference.py \
  --build "$BUILD" --output "$BUILD/independent_common.json" \
  --command-boundary --slew-recovery --general-opportunities --prior-cases "$PRIOR_GENERAL_CASES"
```

必须是空目录；实际用例拒绝覆盖已有evidence。独立重放单独直接调用上面Python；单独CTest选择reference会自动重跑fixture setup，已有数据将正确拒绝，不能删文件或替换FAIL救援。若连同完整CTest首次运行，只能在空目录一次运行。大JSON导出任务后，不变更plant/owner/history。完整period统计必须含采用前deadline拒绝。实际完整argv/env/exit/log在RUN；原500输入SHA、122scope源码/976依赖/库、FAIL与raw归档保存。

本组144实际/独立实验交付有14完整deadline FAIL，所有原FAIL保持；完整数值见实际报告，不以C++ PASS代替任务或实时资格。真实H0/无着陆成功宣称，禁令保持。

## 34. Center显式cold-gap预留的另组共同任务

按[冷预留理论](../reference/CONTACT_COLD_GAP_RESERVATION.md)和§33相同FULL库/新目录/原48源构建，另显式加`-DCONTACT_COMMON_COLD_GAP_RESERVATION=ON`；只有method5设置flag，其他方法及baseline默认不变。Cmake必须同时reservation+nominal FIXED，缺失时configure拒绝。该开关为新离线实验，不能在TRACKING_ONLY/IMPACT_CAPTURE_ONLY未资格域复用；不改变node/YAML/生产控制器或冻结baseline。等模块实际与独立资格后再做共同任务，完整50ms与每实际恢复约束仍单独验收。原三臂/CP旧FAIL不覆盖，命令/result/SHA另存`build/contact_cold_common_execution_20261012`。

## 35. 同输入的有效相邻history与完整共同重放

先复现[history模块](../reference/CONTACT_SEEDED_HISTORY_RETENTION.md)，其精确构建/实际/独立命令及退出码见`build/contact_seeded_history_20261012`内`release_configure.result.json`、`checked_actual.result.json`、`checked_independent.result.json`和`checked_donor_independent.result.json`；再按§34在新空目录构建，保持同FULL库及所有显式flag。不存在第二个history开关：cold-gap分支仅复用原合法warm history，失败仍清空。新组复现命令沿§33实际两CTest和直接Python，勿用单独reference CTest重跑已有fixture。

若必须将新raw写tmpfs，先创建新空`TRACE_DIR`，将`BUILD/cases`设为指向它的symlink；必须在actual前记录该I/O环境。深复制和小记录仍在完整period内，不能与旧磁盘测量混计。封存时排除这个symlink，单独以`BUILD目录名/cases`归档真实`TRACE_DIR`内容，再逐成员对照raw和SHA并写入持久盘。只有持久完整payload验证后才交付完整数据；不删除旧raw/FAIL腾空间。

2026-10-13新48actual/independent退出0，450terminal、125恢复，17,034已记录周期max42.394648ms/0miss（漏25个最终ACK周期，完整计时未验收）；[完整报告](../results/CONTACT_SEEDED_COMMON_EXECUTION_VALIDATION.md)，RUN `build/contact_seeded_history_common_20261012`。仍无actual touchdown或WCET资格，旧FAIL/realH0/运行禁令保持。

本轮RAM重复副本在持久archive逐5,707成员SHA核对和一次完整同名恢复实测通过后已回收，所有raw/FAIL字节仍在原档案。需要访问原cases时先运行`python3 build/contact_seeded_history_common_20261012/restore_raw_cache.py`；该脚本只创建新空目录，核对原archive SHA并逐文件验证，不覆盖已有文件。不清理任何旧磁盘证据。
