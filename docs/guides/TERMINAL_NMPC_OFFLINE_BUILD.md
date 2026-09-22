# Terminal NMPC 数学依赖与 C/C++ 求解工具链构建

日期：2026-09-18。编码前构建契约；实际执行结果/错误/计数只写 [readiness report](../results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md)。模型与输入布局见 [problem formulation](../reference/TERMINAL_NMPC_PROBLEM_FORMULATION.md)。本文命令不运行 landing controller、ROS node、PX4 或 Gazebo。

## 1. 数据流与构建落点

```text
explicit synthetic config + C++ Eigen reference
       ├─ contact core / nominal model GTest
       └─ CasADi expressions -> generated C math/Jacobian
                                -> C++ same-input + finite-difference executable
scalar nonlinear OCP -> acados generated C solver -> C++ real-solve smoke
```

所有生成文件、venv、依赖、构建和测试日志位于主目录忽略的 `build/terminal_nmpc_readiness_20260918/`。重验改用新 RUN，不复用参考树 build/install/log，也不改 `.bashrc` 或系统依赖。以下路径均从仓库根目录构造；shell 变量需要在每个新 shell 重新设置。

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

执行 `git diff --check`、`git diff --cached --check`；检查 hooks、逐文件 diff，按实施计划 allowlist 精确暂存并 `git commit --only -- <实际路径>`。不提交四项受保护修改，不 push。提交前后运行只读保护检查器，比较无关内容与 index、参考树 identity/status/内容；实际 commit 文件列表必须等于授权交付集。

任何未完成门记 FAIL/NOT_RUN；准入未全过不得给 IMPLEMENTATION_READY。本轮结束后停止。下一轮仅在准入通过后直接实现/验证 synthetic ROS-free Terminal NMPC，而不是再次泛化审计。
