# 合成接触窗口 CLI 构建与模型

## 时间、数据与采用

单进程单 episode，JSONL 输入输出，COM NED m、m/s，Hamilton wxyz FRD→NED，实际角速度及指令均为 FRD rad/s，推力 N。绝对时间使用同一合成 epoch，以 50 ms 整数格点更新，plant 以 5 ms 子步推进。初版只支持 `epoch_origin_s = decision_time_abs_s = 1000` s。其他 epoch origin 返回 `UNSUPPORTED_TIMEBASE`，同进程仍可提交合法 init。限制时基使原 Task 的 0.5 s 比较与 canonical forecast 一致，wrapper 用十个整数规划 tick 封顶。本入口支持显式 `KNOWN_MOTION_SYNTHETIC` 解析模型声明、理想当前观测和零计算延迟的消息时间模型。每次决策只构造当时签发的预测网格，不读轨迹历史文件。求解 steady wall time 单独记录。实测预报及覆盖校准待补。

query 用一次性独立 Candidate 实例核查当前同案固定 Tc 的可行候选，缓存公开摘要，私有 witness 随实例销毁。execute 才调用原 ContactWindowTask 与唯一合成 owner。首个合格 WAIT 允许积累一次确认。已经有一次确认且当前候选仍合格时，外部 WAIT 保留这一次确认，不调用可能锁窗的任务转换。候选失效才以原任务的空集合路径清除确认。下一次 COMMIT 必须通过新真实 tick 的原任务确认；包装层不累计私人确认数。即使候选预览与任务的 warm history 得出不同结论，只有后者产生且经 owner 验证的实际 u0 可采用。WAIT 预查原 path39 和四脚区间下界，再由独立合成 approach 在当下重新采用同值 previous 做 ZOH，共 10 步。正式模式交接请求 tick 同样实际重发并冻结本 tick approach 记录，下一 tick 才接受独立合成反馈并允许首条终端命令。独立观测和预报随下一真实 tick 创建。deadline 从 init 到终局固定。第十个合格 WAIT 实际推进到 0.5 s 后，在新 tick 以空机会集交给原 Task 结算。原有限等待结算优先于新求解，且不采用新指令。预接触 5 ms 几何区间的全部原下界须 ≥0，点态 path39/terminal42 继续使用各自原比较。令牌绑定 episode、时刻、预测序号、配置身份和进程会话。入口时刻 Tc 的时间域为单点，名义首触和物理窗均为空。若固定 Tc 到期或没有安全支持动作，调用原 Task abort 并锁存当前实际状态及时刻。如果一次 WAIT 达到该边界，直接返回终态和已执行的 WAIT trace。

## 运动学

设 R_D 为 deck-up 到 NED，R_B 为 FRD 到 NED。n=R_D e_z，p_t=p_D+R_D r_dc，v_t=v_D+R_D(ω_D×r_dc)，r_dc.z=0 且只写 physical 参数，节点 desired contact position/velocity 为零。四足杆臂 a_i=r_bi−r_bg，p_i=p_COM+R_B a_i，v_i=v_COM+R_B(ω_B×a_i)。用 ρ_i=R_Dᵀ(p_i−p_D)，投影臂 (ρ_x,ρ_y,0) 给出同足材料速度。逐足法速为 n·(v_i−v_material)，等于平面有向 gap 的导数，因为 d(n)/dt 项与旋转材料速度项抵消。切速取相对材料速度的面内范数。预测与独立 plant 都以采样绝对时刻减同一 epoch 原点求值。

## 独立合成捕获

最后一个合格终端 u0 持令至 Tc。Tc 处先调用原 task，记录原 RECOVER 和 owner 资格撤销。仅对这个预期退出原因，拥有连续的最后采用记录，且独立实际端点满足原 path39/terminal42 的合成状态，才开独立捕获采用记录，第一条新指令由同刻观测和预测计算，限幅以最后实际 u0 为基准，保留原 Tc 状态和实际时钟。正 gap 允许进入捕获，首触由事件积分器独立定位。其他 RECOVER 或无完整交接记终态。

当前预测给出 deck pose/twist。a_D 只取解析甲板原点升沉加速度，不包含偏置材料点角加速度和离心项，也未完整补偿旋转法向耦合。用上述四足法速平均值 v̄_n。由机体推力沿 −R_B e_z 及牛顿方程沿 n 投影，设 c=n·(−R_B e_z)，得到 F*=[m(n·a_D−g n_z)−0.1 N−35 v̄_n]/c。35 N·s/m 取既有 `postcapture_damping_candidate` 的平均足速阻尼，0.1 N 为既有 STATIC 预载。姿态参考 q_ref=q_D⊗(0,1,0,0)，用当前 q_B 的最短旋转误差 rotvec(q_B⁻¹q_ref)，以 25 s⁻¹（取原 rate actuator 时间尺度的倒数）生成校正，叠加 R_Bᵀ R_D ω_D。该反馈的局部静态退化在水平对齐且零速时给出 mg−0.1 N、零 rate。每 50 ms 投影到原 0–30 N、各轴 ±1.5 rad/s 盒与上条采用 ±3 N、±0.15 rad/s 区间的交集。饱和值如果因浮点舍入超出 slew，以 nextafter 朝上条采用值收紧一次，再严格重验 box/slew。有效当前状态与合法甲板姿态还须满足 c>0.5。证据、footprint、状态或时间无效即进入 RECOVER。比例姿态增益属于未资格化的新合成反馈。积分失败封存最后已接受状态，单列可取得的 trial、候选首触事件、post_dt 与失败原因，缺失量写 null。实际角速由积分器保留，首触后即使反弹也不以 rate 指令重置。Fn 和冲量均为原 Kelvin–Voigt 模型代理。

## 验证步骤

先验证重复 query 字节等价、过期令牌拒绝、WAIT 后原 deadline 和独立状态推进、解析偏置速度、有限 WAIT 自动收口及终态身份。直接回归通过解析水平悬停的 5 ms 原区间采样验证 ±5e−11 m 边界，并用数学单测检查 c=0.5、非法值和实际一 ULP 的 slew 饱和。再执行冻结动态输入两臂，核对实际加载库、u0、连续时钟和原始采样驻留覆盖。

## 依赖和隔离构建

本机使用 Ubuntu 22.04 x86_64、G++ 11.4、CMake 3.22.1、Ninja 1.10.1、Eigen 3.4.0、GTest 1.11.0、nlohmann JSON 3.10.5、OpenSSL 3.0.2、Python 3.10 和 matplotlib 3.5.1。后两项用于回归及绘图。系统依赖可在有权限的复现主机用 Ubuntu 对应版本的软件包安装。

```bash
sudo apt-get install g++-11 cmake ninja-build libeigen3-dev libgtest-dev \
  libssl-dev nlohmann-json3-dev python3 python3-matplotlib
```

另需 acados 接口/库及两臂生成头文件和库。acados 43354449192aa51557abda37d1bc17d907077354、BLASFEO 6d1d20cc50728ae7208cfb33af0810cabf6686ca、HPIPM 002438be7babe62e99a6ead55474ce435b3e59a2。CasADi 3.6.7 和 renderer 仅用于生成。可复用同 SHA 工件，或遵循[原消融构建 §1–2](TERMINAL_CENTER_RELATIVE_ABLATION_BUILD.md#2-只读依赖和冻结身份)的平台与版本要求，分别以 `scripts/generate_terminal_center_relative_ablation_ocp.py --variant "$ARM" --config "$CFG" --acados-source "$ACADOS_PREFIX" --output "$RUN/$ARM/generated"` 生成，使用固定环境和参考 JSON。生成产物若因编译环境变化而有不同 hash，需要重新核验身份，固定配对 runner 会拒绝它。本轮所用生成库是本机工件。原生成 manifest 和依赖哈希保存在证据目录。

从本仓库根目录运行。令 `ACADOS_PREFIX` 指向依赖前缀，`CP_DIR` 和 `CR_DIR` 分别含 CONTACT_POINT 和 CENTER_RELATIVE 的同版生成库及头文件。每臂单独配置、编译和启动；两者 solver 请求 variant 都用原 `kFull`。程序使用 `dladdr` 找真实绑定库并在接收消息前校验规范路径及 SHA-256。

```bash
set -euo pipefail
D=src/aruco_precision_landing_cpp/test/contact_window_interface_offline
RUN=$(mktemp -d /tmp/contact-window-interface.XXXXXXXX)
export MPLCONFIGDIR="$RUN/mpl"
SO=libacados_ocp_solver_terminal_landing.so
for ARM in CONTACT_POINT CENTER_RELATIVE; do
  G="$CP_DIR"
  if [ "$ARM" = CENTER_RELATIVE ]; then G="$CR_DIR"; fi
  timeout -k 2s 240s cmake -S "$D" -B "$RUN/$ARM" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=/usr/bin/g++-11 \
    -DACADOS_PREFIX="$ACADOS_PREFIX" -DTERMINAL_LANDING_DIR="$G"
  timeout -k 2s 240s cmake --build "$RUN/$ARM" --target contact_window_cli window_safety_test -j2
  timeout -k 2s 10s "$RUN/$ARM/window_safety_test"
  HASH=b73525a8abdba0d863a5c78e00ab57a616afc419e1d4cf2b4d3e0913552224e7
  if [ "$ARM" = CENTER_RELATIVE ]; then
    HASH=25d62ae848f497c8d97463d99555a0e6eb2ffe2bd92df24a3601236a7d9667a8
  fi
  timeout -k 2s 30s python3 -B "$D/contract_test.py" \
    "$RUN/$ARM/contact_window_cli" "$G/$SO" "$HASH" "$D/example_init.json"
done
```

需要重跑动态配对时，沿用上述环境另行执行以下命令。

```bash
timeout -k 2s 90s python3 -B "$D/run_pair.py" "$D/example_init.json" "$RUN/pair" \
  "$RUN/CENTER_RELATIVE/contact_window_cli" "$CR_DIR/$SO" \
  "$RUN/CONTACT_POINT/contact_window_cli" "$CP_DIR/$SO"
```

目标产物为每臂 `contact_window_cli`、契约回归的 PASS 行及配对目录中的双臂 JSONL、CSV/JSON、身份清单和 SVG。进程 0 表示成功完成消息处理，episode 结果由 JSON 的状态判定。预定场景为解析 heave+roll，去除旧 COMBINED 的平移和 pitch，保留其 heave/roll 参数。输入显式冻结原对齐进场构造的 30 mm 等效点 gap、0.03 m/s 靠近速度、采用推力和角速，并指定甲板 y 偏置 10 mm。seed=0 表示确定性无随机扰动，令牌随机会话盐与 plant 无关。场景 SHA 在实验前已记录。初始真实 previous 与独立参考均来自示例显式字段。

## 调用与支持矩阵

起动任一已校验的 `contact_window_cli LIB SHA256`，用同一 stdin/stdout 会话逐行交互。首行发送压缩为一行的 `example_init.json`。随后发送 `{"action":"query"}`，按当前响应中的令牌发送 `{"action":"execute","decision":"WAIT","query_id":"本次令牌"}`。活动 WAIT 响应包含 `next_query`，可直接使用新令牌，或重复 query 读取同一结果。收口时直接返回终态。具备两个不同 tick 的原模型确认和 owner 资格后，COMMIT 才会应用终端指令。query 中的 `commit_feasible` 是候选预查和采用前置判断，实际采用由原任务再次解算和主权门确认。已有调用级测试消费 `example_expected.json` 中的非计时断言。会话只建立一个 episode，至多处理 128 条请求。stdout 每请求一条 JSON，backend 诊断转到 stderr。预览返回完整 `candidate_reason`、`candidate_solver_failure` 和 `candidate_raw_backend_status`，未调用求解器时原状态码为 null。终态响应封存最后实际观测时刻、状态、采用记录和终止原因。其后合法身份的 query/execute 返回同一终态，终态没有活动令牌，也不重新求解或推进。

最简 query 只需 `action`，最简 execute 只需 `action`、`decision` 和当前 `query_id`。两种请求都可独立附带下列身份字段，并应直接回传当前 query 的值。首次 query 也可省略全部身份字段。

| 可选身份字段 | JSON 类型与匹配要求 |
|---|---|
| `episode_id` | 字符串，等于当前 episode ID |
| `decision_time_abs_s` | 有限数值，精确等于当前绝对决策时刻（秒） |
| `forecast_sequence` | 整数，等于当前预报序号 |
| `configuration_fingerprint` | 字符串，等于当前配置指纹 |

显式字段类型无效（包括 null）返回 `INVALID_INPUT`。类型有效但与当前身份冲突返回 `STALE_QUERY`，即使 execute 携带有效令牌也会拒绝。拒绝保留当前 query、令牌、plant、采用指令和确认状态。合格 WAIT 将 plant 推进 50 ms，继续活动时更新令牌，旧令牌随即失效。终止后显式身份应从终态响应回传，尤其是最后已接受子步的绝对时刻。

| 能力 | 本入口范围 |
|---|---|
| init | 显式 COM NED、FRD omega、previous 采用时间/epoch/身份、独立合成参考、偏置、时间域及解析预报来源 |
| query | 当前已发布合成 1 s 预测切片，一个固定候选 Tc、逐足名义量及覆盖余量，重复读取幂等 |
| WAIT | 可行时独立 50 ms，10 个 5 ms 子步，下一真实 tick 刷新预测与规划；显式持令采用 |
| COMMIT | 仅内部固定候选，经既有双 tick 和 owner 采用；同版 NMPC 逐 tick 使用实际反馈；不可由外部指定恢复、候选或替代指令 |
| 捕获 | 原 owner 退出后独立合成法向/姿态反馈，使用原接触事件积分器；首触和驻留见实跑记录 |
| 物理触地窗 | `PHYSICAL_TOUCHDOWN_WINDOW_NOT_YET_AVAILABLE`，首触时刻及窗为 null |
| 真实预报、校准不确定性 | `NOT_QUALIFIED`；解析切片的数值膨胀与统计预测覆盖无关 |
| 首触脚冲击约束 | 原逐足 gap/vn/vt 约束及等效点冲击代理；缺具体首触足冲击约束 |
| 真实模式采用、实时及在线 | 仅离线机制 |


## 冻结运行包 contact-window-offline-20261201

归档 `/home/j/.devspace/worktrees/ws_aruco_landing-bfd6d961-8dfd11ad/build/contact_window_rl_interface_20261201/portable-runtime/contact-window-offline-20261201.tar.gz`，3,237,892 字节，SHA-256 `692468651288a78f93cf9a6ac13d157fd01412a306772eec88ecd5e9122d4a47`。两臂 ELF、launcher、原五库、场景与源码的逐项身份见[包清单](../../build/contact_window_rl_interface_20261201/portable-runtime/runtime-manifest.json)。原 runner SHA 为 `69bd09501c14ac95c09f76f461fbb29ba8a0d44af095940d75c1a9fd472ef223`。包内 README 给出两臂契约、配对和交互调用命令。两臂通过本机新解压目录验证，异机与 wlsea1 尚未验证。

在可使用已有 SSH 通道的接收端，将 `SSH_ENDPOINT` 设为已知 SSH 登录目标。命令中的路径位于本机，当前没有传输记录。

```bash
ARCHIVE='/home/j/.devspace/worktrees/ws_aruco_landing-bfd6d961-8dfd11ad/build/contact_window_rl_interface_20261201/portable-runtime/contact-window-offline-20261201.tar.gz'
FILE=${ARCHIVE##*/}
scp "${SSH_ENDPOINT:?set your existing SSH destination}:$ARCHIVE" "./$FILE"
printf '%s  %s\n' '692468651288a78f93cf9a6ac13d157fd01412a306772eec88ecd5e9122d4a47' "$FILE" | sha256sum -c -
mkdir contact-window-runtime
tar -xzf "$FILE" -C contact-window-runtime
cd contact-window-runtime
sha256sum -c SHA256SUMS
```

运行依赖为 Ubuntu 22.04 x86-64 的 glibc 2.35 / loader、libstdc++、libgcc_s 和 OpenSSL 3。ELF/库实测所需最高版本符号为 GLIBC_2.35、GLIBCXX_3.4.29、CXXABI_1.3.9、OPENSSL_3.0.0。两 CLI ELF GNU note 声明 x86-64-baseline，整包最低 CPU 指令要求为 UNKNOWN。执行测试使用 Python 3.10.12 和 matplotlib 3.5.1。CLI 通过 loader `--inhibit-rpath '' --library-path` 从每臂及共同库目录加载，launcher 原样传递库路径和 SHA。冻结库无需重新生成，运行无需构建工具或 ROS。

按前文双臂 Release 构建后，可用以下命令打包，其中 `GENERATED_ROOT` 包含 `CONTACT_POINT/generated` 和 `CENTER_RELATIVE/generated`，`ARCHIVE_OUT` 为一个新文件。

```bash
python3 -B "$D/package_runtime.py" "$RUN" "$GENERATED_ROOT" "$ACADOS_PREFIX" "$ARCHIVE_OUT"
```

同刻对齐示例见[材料点夹具](../../src/aruco_precision_landing_cpp/test/contact_window_interface_offline/material_at_epoch.json)。冻结例在 1000 s 输出 NED normal `[0, 0.0026136297603507083, -0.9999965844639049]`、偏置点 p（m）`[0, -0.009999965844639047, 0.001468245027132485]` 和 v（m/s）`[0, 3.063727295617994e-7, 0.004826634623456011]`。两臂契约对照该样本至绝对误差小于 1e−15。
