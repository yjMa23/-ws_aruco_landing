# 中心相对与接触点相对终端 NMPC 消融构建合同

本轮交付 [理论合同](../reference/TERMINAL_CENTER_RELATIVE_ABLATION.md) 和本指南。以下实现与命令属于 ChatGPT 独立验收后的下一代码任务。构建为 Linux ROS-free、C/C++17、纯离线合成。两臂读取同一份冻结请求和配置，生成、编译、加载、求解及证据均在新外部目录内。依赖沿用 [原离线工具链](TERMINAL_NMPC_OFFLINE_BUILD.md) 和 [impact 构建](TERMINAL_IMPACT_ABLATION_BUILD.md)。

## 1. 实现落点和调用顺序

1. 新增 `scripts/generate_terminal_center_relative_ablation_ocp.py`，入口为 `--variant {CONTACT_POINT,CENTER_RELATIVE} --config FILE --acados-source DIR --output DIR`。调用原 [canonical builder](../../scripts/generate_terminal_landing_ocp.py) 的 `build_ocp(config, output, 'EXACT', 0, 'PROJECT', 1e-8)`。CONTACT_POINT 不改表达式。CENTER 从 `model.x,u,p` 切片，在该入口内构建 `rho_B,e_p,e_v`、中心行与常数行，再拼接原未改行。覆盖 `cost_y_expr,cost_y_expr_e,con_h_expr,con_h_expr_0,con_h_expr_e`，保持参数、权重、离散动态及上下界。导出同一生成流程中的可调用符号表达式核对函数，由独立数值参考验值和导数。使用 pinned `AcadosOcpSolver.generate` 和 `AcadosOcpSolver.build` 输出 `acados_solver_terminal_landing.h`、生成 C、`libacados_ocp_solver_terminal_landing.so`、`terminal_landing.json` 和 `manifest.json`。配置 JSON 的 GN 值是 canonical 默认配置，两个实验臂均显式使用现有已资格化 EXACT/PROJECT/cond_ric=0。SQP、PARTIAL_CONDENSING_HPIPM、MERIT_BACKTRACKING、cond_N=5、qp_ric=0、LM 1e−6、原 NLP/QP 迭代上限100及容差1e−8保持。
2. 仅在 [standalone CMake](../../src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/CMakeLists.txt) 加入显式选项 `TERMINAL_CENTER_ABLATION=ON` 和构建目标 `terminal_center_relative_ablation`、`terminal_center_relative_ablation_test`。复用 `terminal_nominal_reference`、原 solver、snapshot 与 continuous plant，启用 `TERMINAL_CURVATURE_GUARD=ON`。GTest 套件 `TerminalCenterRelativeAblationMath.*` 只验算术、生成函数和独立门夹具。CMake 每次只选一个 `TERMINAL_LANDING_DIR`，按项目既有头文件、链接库与 BUILD_RPATH 模式构建。两臂同名 `terminal_landing_*`、不得在同一进程加载。每个 runner 用 `dladdr` 确认实际 solve 符号库的规范绝对路径，和 manifest 核对库及依赖哈希。根/ROS 包 CMake 和在线接口保持原样。
3. 新增上述目录中的 `terminal_center_relative_ablation.cpp` 和 `terminal_center_relative_ablation_test.cpp`。runner 支持 `--freeze-request DIR` 以及 `--request FILE --output DIR --expected-library FILE`。从 `reference_scenario(kRollPitch)` 及 [`terminal_nmpc_snapshot.cpp`](../../src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_snapshot.cpp) 的 `make_request(...,0)` 构造一次请求，设置 `fixed_terminal_time_s=epoch_origin_s+1.0`。沿用现有 `write_snapshot_json` 写 `request.json`。在 `terminal_nmpc_snapshot.{hpp,cpp}` 增加仅供此入口使用的 `encode_fixed_pair_request` / `decode_fixed_pair_request`，用于写读 `request.bin`。使用独立 schema、既有 little-endian Writer/Reader、原 N20 字段和附加绝对 Tc 的 binary64 位模式。具体布局为 `Writer.text("terminal-center-relative-fixed-request-v1")`、对请求副本清空 Tc 后的 `put_request`、`Writer.real(Tc)`。解码按反向步骤并检查 EOF、有限时钟、N20、offset=0、observed grid 缺省和 full variant。原 Snapshot/encode_request schema 与 fixed 拒绝契约保持。按历史 JSON 的完整 `request` 对象逐字段比较，包括 IEEE 754 解码位、源、epoch、时间、原历史控制、54D 参数中来自请求的段及两个派生零 flags。原 JSON 仅包含 request 的物理33 与 deck19 和 variant，因此 flags 以生成的参数和实际后端绑定核对。比较请求对象，不绑定外层历史初始化诊断。两进程共同读取这一份 bin，各自重编码 `encode_fixed_pair_request` 并比较 SHA-256。任何身份差异都停止，不修改冻结输入来获取可行结果。
4. 两 solver 都调用 [`TerminalNmpcSolver::diagnose_once`](../../src/aruco_precision_landing_cpp/src/terminal_nmpc_solver.cpp) 的 `kResetCold` 路径。新进程、新 capsule，清除 dual/QP 和记忆，首状态用原请求，冷输入全部填 `previous_control`，原 RK4 rollout 后通过初始化快照比对 (z,u,\pi,\lambda)。配对全程确定性，无新增随机样本或种子。保持默认 MERIT，保留真实 raw status、guard、KKT 及耗时。禁止 warm、braking retry、失败末态重启或跨臂共享历史。同一现有 solver 以 kFull 对两臂走原物理 reachability 前置检查和 full 外层验收。raw0 的完整迭代从 `attempts.back().final_iterate` 读取用于独立 CENTER 内层核验，即使原 full 门已拒绝也只输出诊断。没有 raw0 或没有可读迭代时内层资格为 `UNAVAILABLE`，不得从失败迭代提取可执行控制。CONTACT_POINT 同样重算其原内层行。采用只允许原 validated candidate、独立内层验值通过及原连续门通过的组合。现有 solver 签名、默认行为、公开结果类型及生产源码无需修改。
5. 最窄执行入口在离线 [full-duration harness](../../src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_nmpc_full_duration.cpp) 及其头文件，抽取原首周期采用后的连续检查为共用函数，原 episode 仍走该函数。新 runner 只尝试执行首个 .05 s 区间。沿原左右极限、.005 s 步进、.0025 s 重放、解析 ZOH、区间几何下界、path39/原始 gap、首失败停止及原 1e−9 / 1e−10 积分比较门。保留原 (T_c) 的候选 terminal42 检查，首区间结束不冒充实际 (T_c) 到达。首命令建议与采用分开记录，右极限拒绝时实际执行时长为 0；子步失败保留真实已执行时间。输出目录已存在即失败。
6. 新增同目录 `run_center_relative_ablation.py` 实现下列三个子命令，负责顺序执行两臂、身份核查、独立结果比对和日志边界。独立算术参考以理论公式计算前后各索引，并以原 C++ full 模型交叉核对。所有 CMake、Python、生成器 subprocess 的工作目录设为外部 RUN 或其子目录。

## 2. 只读依赖和冻结身份

已有工具链来源由封存 FULL 的 CMake cache 指向 `/home/j/ws_aruco_landing/build/terminal_nmpc_readiness_20260918`。该路径仅作只读依赖定位，实际新输出必须使用 `/tmp`。本轮确认 acados、BLASFEO、HPIPM、renderer 的 Git 身份与共享库哈希，并定位冻结请求与 Python 发行版元数据。系统包已定位到 Python 3.10.12、GCC/G++ 11 系列、CMake 3.22.1、Eigen 3.4.0、GTest 1.11.0。下一任务运行预检以核对实际解释器导入、CMake 选中的包及链接器解析结果。

在当前 worktree 的 Bash 中执行下列预检。所有路径可以由同身份只读副本重定向。预检失败记 `BLOCKED_BUILD`，带缺失或不匹配的文件、预期和实际 hash/版本与退出码。已有冻结 legacy cycle-2 历史输入无需作为本首请求的替代或构建依赖。封存的首请求目录只有 JSON，未发现对应的 fixed-time 二进制快照。若上述 JSON 对象校验失败且没有同身份输入，配对记 `BLOCKED_BUILD`，不得冒用 legacy cycle-2。

```bash
set -euo pipefail
export SRC="$(git rev-parse --show-toplevel)"
export DEPS="/home/j/ws_aruco_landing/build/terminal_nmpc_readiness_20260918"
export PY="$DEPS/venv/bin/python"
export ACADOS_SOURCE_DIR="$DEPS/deps/acados"
export TERA_PATH="$DEPS/deps/tera_renderer/target/release/t_renderer"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib"
export PYTHONDONTWRITEBYTECODE=1 PIP_NO_INDEX=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export CFG="$SRC/src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json"
export LOCK="$SRC/scripts/terminal_nmpc_requirements.lock"
export OFFLINE="$SRC/src/aruco_precision_landing_cpp/test/terminal_nmpc_offline"
export FROZEN="/var/tmp/terminal_impact_ablation_qualified_20261012/FULL"
export HIST_REQ="$FROZEN/release_final/cases/SYN_ROLLPITCH/request_0/request.json"
export RUN="$(mktemp -d /tmp/terminal-center-relative.XXXXXXXX)"
cd "$RUN"
test -x "$PY"
test -x "$TERA_PATH"
test "$(git -C "$ACADOS_SOURCE_DIR" rev-parse HEAD)" = 43354449192aa51557abda37d1bc17d907077354
test "$(git -C "$ACADOS_SOURCE_DIR/external/blasfeo" rev-parse HEAD)" = 6d1d20cc50728ae7208cfb33af0810cabf6686ca
test "$(git -C "$ACADOS_SOURCE_DIR/external/hpipm" rev-parse HEAD)" = 002438be7babe62e99a6ead55474ce435b3e59a2
test "$(git -C "$DEPS/deps/tera_renderer" rev-parse HEAD)" = c41c5a03a03a42d3ac5084ddcd415502f7721b05
printf '%s  %s\n' \
  13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466 "$CFG" \
  42a06528caf511cd8d2cdc12316c8bfb5529d501f809ebaa1ac8358a74dff508 "$LOCK" \
  02202f732344080e4fe62d6138263adf805611a388f72da351bbeec38fd2336b "$HIST_REQ" \
  b73525a8abdba0d863a5c78e00ab57a616afc419e1d4cf2b4d3e0913552224e7 "$FROZEN/generated/libacados_ocp_solver_terminal_landing.so" \
  c6e871e8530055661739597ce94dc35615767d7a8ae789912a8597967d2b2bcc "$TERA_PATH" \
  3383083123db1dd746fd794dd42af4def299028866db5de62d41542280b8b4b0 "$ACADOS_SOURCE_DIR/lib/libacados.so" \
  9c3e3365a6ae952069e1d17af46e5d35430657f17d18c4583d917170893e9426 "$ACADOS_SOURCE_DIR/lib/libblasfeo.so" \
  dd5db38c0066b727e06eb3e1b43f7e34a4f995f865d2b40f86c8504557126bf1 "$ACADOS_SOURCE_DIR/lib/libhpipm.so" |
  sha256sum -c -
"$PY" - "$LOCK" "$ACADOS_SOURCE_DIR" <<'PYTHON'
import importlib.metadata as metadata
from pathlib import Path
import sys
import acados_template
import casadi
assert sys.version_info[:2] == (3, 10)
assert casadi.__version__ == '3.6.7'
template_root = Path(sys.argv[2]) / 'interfaces/acados_template'
assert Path(acados_template.__file__).resolve().is_relative_to(template_root.resolve())
for line in Path(sys.argv[1]).read_text().splitlines():
    if line and not line.startswith('#'):
        name, version = line.split('==')
        assert metadata.version(name) == version, name
PYTHON
dpkg-query -W cmake g++ libeigen3-dev libgtest-dev python3.10
cmake --version
c++ --version
```

复用已存在的锁定 venv。若仅缺 venv，且已有同版本本地 wheelhouse，可在 RUN 内执行 `python3.10 -m venv "$RUN/venv"`，以新解释器运行 `-m pip install --no-index --find-links "$WHEELHOUSE" -r "$LOCK"`。acados_template 仅从固定 checkout 构造 wheel（`pip wheel --no-index --no-deps --no-build-isolation`，源文件先复制到 RUN 内的临时包构建目录，不含生成库），再离线安装。对这种安装方式用 wheel hash、包文件 hash 和来源清单代替上面的 editable 路径断言，其余验证照常。本轮未找到或验证 wheelhouse，缺已存在的固定 venv 且无可验证本地 wheel 输入时记 `BLOCKED_BUILD`。依赖未知、缺 renderer/库/原请求均停止，无下载、付费依赖、系统安装或仿真。

## 3. 三条有界验收命令

以一个新 RUN 执行下列三条，前一条失败时保留证据。未来脚本各子命令均必须保留完整退出码。总任务从预检至封存最多 2700 s，单命令最多 120 s。下列 118 s timeout 加 2 s 强制截止内顺序执行，不后台续跑或超时重试。日志为 stdout/stderr 合并，每条最多 5 MiB 加一个溢出探测字节；`head` 提前关闭导致的超限退出及探测字节均记 `BUDGET_EXCEEDED`，封存原日志。预检和简短身份摘要共剩余近 1 MiB，整个日志预算硬限 16 MiB，禁止保存其他无界 CMake 或测试日志，已有 CMake 缓存/构建内部诊断若计入日志须计总额。原始结构化请求、有限轨迹、生成物及哈希另计，保留全部失败证据。

```bash
timeout -k 2s 118s "$PY" "$OFFLINE/run_center_relative_ablation.py" build --source "$SRC" --run "$RUN" --config "$CFG" --acados-source "$ACADOS_SOURCE_DIR" 2>&1 | head -c 5242881 > "$RUN/build.log"
timeout -k 2s 118s "$PY" "$OFFLINE/run_center_relative_ablation.py" arithmetic --run "$RUN" --config "$CFG" 2>&1 | head -c 5242881 > "$RUN/arithmetic.log"
timeout -k 2s 118s "$PY" "$OFFLINE/run_center_relative_ablation.py" pair --run "$RUN" --config "$CFG" --frozen-request "$HIST_REQ" 2>&1 | head -c 5242881 > "$RUN/pair.log"
```

- **build**。对两个臂分别从该臂空工作目录运行新 generator，参数如 §1，目标为 `$RUN/$ARM/generated`。另用现有 `scripts/generate_terminal_nmpc_model.py --config "$CFG" --output "$RUN/math"` 生成一次共用 CasADi C。从 `$OFFLINE` 配置 CMake 到 `$RUN/$ARM/build`，传 `-DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DTERMINAL_CENTER_ABLATION=ON -DTERMINAL_CURVATURE_GUARD=ON -DACADOS_PREFIX="$ACADOS_SOURCE_DIR" -DPython3_EXECUTABLE="$PY" -DTERMINAL_GENERATED_DIR="$RUN/math" -DTERMINAL_LANDING_DIR="$RUN/$ARM/generated"`。`cmake --build "$RUN/$ARM/build" --target terminal_center_relative_ablation terminal_center_relative_ablation_test -j2`。验两个实际 .so、符号、有效 solver options、生成代码、依赖和二进制 SHA，初始 NH0=39 以真实函数证据确认。源码及加载哈希、完整 argv、退出码、允许的依赖/线程配置、时间与字节计数入 manifest。CONTACT_POINT 必须证明与 canonical 表达式和冻结 FULL 的有效选项一致，不要求不同构建路径产出可执行库逐字节相同。
- **arithmetic**。各进程直接运行各自 GTest binary 的 `--gtest_filter=TerminalCenterRelativeAblationMath.*`，不调用 solve。覆盖所有行、stage0/path 对齐、原动力学与控制记忆、平移状态与导数、零速和有转速反例、移除行恒值和零导数及共用拒绝门。生成函数值/Jacobian/Hessian 与符号参考误差 ≤ 1e−9，独立有限差分沿原 impact 资格的相对步长 1e−6、预算 (3e{-6}+2e{-5}|fd|)。冻结场景驻点若碰到原分段域，依原资格流程验证可微分样本和约定，禁止调容差。两臂 preflight 都通过后才可求解。
- **pair**。从 CONTACT_POINT runner 一次性冻结请求并验证历史 request 对象。顺序启动两份 runner，分别写入 `$RUN/$ARM/pair`，同时记录 PID、各算子实际库路径和两个相同的请求/初始化 hash。每臂最多一次真实 backend 调用及一个首采用区间。独立汇总须将 `solver_called`、raw 状态/耗时、KKT/曲率、内层验证、外层 accepted/denied 与拒因、(u_0) 建议、实际应用命令及使用时间分列。未产生项写空值和原因。raw0 但拒绝时可单列诊断迭代的首输入，并标明未采用。原 solve 截止覆盖其现有候选验收，独立比对与 plant 时间另记。每臂分别保存每足 gap、带符号法速、两轴切速及范数，原虚拟点 raw/smoothed J/E/separation，预测 (T_c) 终端与实际采样分开。首触字段包含绝对时刻或可证区间、足编号（并列全记）和数据来源。预测节点或执行区间内无证据时记 `NOT_OBSERVED` 或 `UNRESOLVED`，不得从接近、高度阈值或预测外推制造首触事件。记录每臂超过 50 ms 的次数、1 s 开发截止、2700 s/16 MiB 用量和所有缺失证据。

算术/构建通过、两边实际调用、候选资格、实际控制采用及是否有可比较执行分别判定。一臂被拒仍保留真实配对，双方均有实际采用证据才可比较执行命令及首区间响应。原开发预算超过 50 ms 需照实记录，不能据此推导实时性。没有资格化候选时，独立门夹具只提供拒绝证据。DATA_GAP、原冻结基线和控制权限保持，管理树 017 的接受范围仍限于只读设计。本合同进入 ChatGPT 独立验收后，再下发真实代码任务。

## 4. 封存最终迭代逐行复算

使用第 2 节的冻结 Python 3.10、CasADi 3.6.7 与 acados_template。输入为封存配对中的 `frozen/request.bin`、两臂的 `initialization.bin`、`solve.json`、`adoption.json`、`first_interval.json` 及记录的库路径和生成 manifest。脚本核对库路径与 SHA-256，并按请求二进制 codec 将 epoch 相对秒和绝对 Tc 分别解码。以 `deck19 + physical33 + flags2` 对照各节点提交参数。姿态为 Hamilton wxyz，位置与速度为 NED m、m/s，角速为 FRD 或 deck-up rad/s，推力为 N。终端角速来自最终节点的命令记忆。

在当前工作树执行下列有界命令。唯一输出目录由 `mktemp` 创建，每臂 JSON 小于 2 MiB，采用独占创建。

```bash
DEPS=/home/j/ws_aruco_landing/build/terminal_nmpc_readiness_20260918
export FROZEN_PAIR=/tmp/terminal-first-interval.TmBxl8uE
OFFLINE=src/aruco_precision_landing_cpp/test/terminal_nmpc_offline
RESULT=$(mktemp -d /tmp/terminal-inner-rows.XXXXXXXX)
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR="$RESULT" ACADOS_SOURCE_DIR="$DEPS/deps/acados"
timeout 35s "$DEPS/venv/bin/python" -B \
  "$OFFLINE/terminal_center_relative_inner_rows.py" "$FROZEN_PAIR" "$DEPS" "$RESULT"
(cd "$OFFLINE" && timeout 35s "$DEPS/venv/bin/python" -B -m unittest -v test_terminal_center_relative_inner_rows)
```

每臂比较 1237 个 OCP 行，另加初始路径的 39 个独立行与 39 个初始路径恒等比较。以手写运动学和尺度计算对照 builder，记录双方原值、绝对误差、约束裕度及首个失败节点/索引。验值绝对容差为 `1e-10`，严格检查停用行及 legacy flags 的常数，约束边界维持原 `[0, 1e12]`。成本按文档的 stage `dt/2` 与 terminal `1/2` 加权再对照封存后端最终成本。退出 0 表示双臂数值通过，1 表示数值验值失败，2 表示输入或依赖阻塞。该入口只做离线函数求值，采用和执行以原封存证据为准。


## 5. 闭环逐周期证据

全时长 harness 在完整请求之后保存 `result.json`，其 schema 为 `terminal-nmpc-full-duration-compact-result-v1`，并显式标记 `bulk_diagnostic_omitted: true`。每个 curvature event 保留有效性、投影、失败原因及标量，省略 `hessian_before`、`hessian_after`、`dynamics_a`、`dynamics_b`、`reduced_before` 和 `reduced_after`。每个 attempt 省略 `cached_linearization` 整块。状态、残差、原拒绝、候选和约束证据沿用原字段，原失败的空候选及可用性标记仍保留。两参数 `write_result_json(path, result)` 调用默认写完整格式，可用于另存原始诊断。

复核每个周期使用 request 的物理参数、绝对时刻、`x0` 与 `previous_control`，将已验证候选的 `u[0]` 与 episode 的已记录命令核对。按 episode 的合成运动配置、相对时刻和实际执行时长重算 5 ms ZOH 步、左右极限、四足几何和区间下界。终局用最后实际状态和最后实际命令核对原 terminal42、原始 gap 与 episode 状态。对失败周期保留请求及结果，并按 episode 核对该周期命令是否采用以及实际推进时长。生成配置、加载库和依赖身份随运行在外部 manifest 与 linkage 中绑定。

下列定向回归使用 §2 的 C++17 工具链及已锁定的 acados 依赖。令 `OFFLINE` 指向当前工作树的 standalone 源目录，`MATH` 指向原生成 CasADi C 目录，`LANDING` 指向冻结 CONTACT_POINT 库目录，`ACADOS_SOURCE_DIR` 指向固定 acados 前缀。先按原 manifest 和 §2 核验库哈希。

```bash
set -euo pipefail
RUN=$(mktemp -d /tmp/terminal-compact.XXXXXXXX)
timeout -k 2s 118s cmake -S "$OFFLINE" -B "$RUN/build" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DTERMINAL_CURVATURE_GUARD=ON \
  -DTERMINAL_FULL_DURATION=ON -DTERMINAL_GENERATED_DIR="$MATH" \
  -DTERMINAL_LANDING_DIR="$LANDING" -DACADOS_PREFIX="$ACADOS_SOURCE_DIR"
timeout -k 2s 118s cmake --build "$RUN/build" --target terminal_nmpc_full_duration_test -j 4
mkdir "$RUN/evidence"
(cd "$RUN/evidence" && timeout -k 2s 118s ../build/terminal_nmpc_full_duration_test \
  --gtest_filter=TerminalFullDurationEvidence.CompactResultKeepsSolveEvidence)
```

预期获得一个测试通过及同一冻结首周期求解的 `frozen_full.json`、`frozen_compact.json` 和 `frozen_full_request.json`。回归另输出非法终止时间对应的 `rejected_full.json` 和 `rejected_compact.json`，该拒绝不调用后端。两种结果的共有字段逐字节一致。测试仅求解一次 CONTACT_POINT 静止首请求。
