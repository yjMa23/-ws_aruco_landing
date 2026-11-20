# 已认证当前状态速度交集：理论、实现与验证边界

2026-11-08。本文件为实现前冻结的ROS-free observed STATIC producer合同；旧velocity版0—359数学结论及原第8次390失败按原身份保留。q-ray/routing v2经fresh构建、实际检查及CodeReview后冻结。修复版0—390（391观测）Source已由producer、完整独立reader及worker/supervisor自然0封口，root也已实际观察工具session61868自然EXIT0并封存observer。reader实际10122.189秒，独立核验391观测、216发布、59400完整当前P、237600端点证书及43200连续cell；receipt SHA `86871ad62f9a9a1b1167b58608d9f6b0c5df2893dafd85679d7da085ebcf9f61`，observer SHA `aecbe148e7d519f51b5a8f8ad87b05c7e5fc857a6f863eee611f3f01152f9b49`。这只授新Source前缀的数学结论，不替代完整任务或50ms资格。新preflight及assembly已实际通过，唯一Full9已在原账本登记第9次并真实运行（root工具session96539）。截至2026-11-08 17:25:25 UTC的只读快照，接近已实际ADOPT/commit至tick305/模型15.25秒，Source记录到tick307；ENTRY、PLAN及终端ADOPT均0。完整功能仍在运行且未经最终独立验收，strict及本次视频尚未执行。当前事实见[SYSTEM](SYSTEM_OVERVIEW.md)。

本文件下文保留当时96GiB/0—359及reader-only128MiB合同，不据其授新运行。新112GiB反向路由已经第9次真实预检及assembly准入，Full9正在运行；本次哈希预检授权112GiB，主监督及Source/receipt使用授权的112GiB配置；harness另有逐周期storage_budget.py CLI检查，仍采用默认96GiB，当前已见检查均PASS且未触限。因此不能称全链所有guard均为112GiB；当前96GiB检查未构成实际容量阻塞，112GiB准入与该额外门的差异保持记录。最新两FS/prefix7/full32/complete strict≥30GiB（本次32292975200B）/build0.5/videoQA2GiB实测规划见[SYSTEM](SYSTEM_OVERVIEW.md)和[PLAN](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point390_resources_20261108/PLAN.md)，不是未来字节上界。

## 1. 问题、范围和不可改变项

现有 `contact_global_position_publication_offline/physical.cpp` 使用同一原 P 上两个位置端点的独立区间，经 `(E_H-E_0)/0.16` 加物理曲率余项产生速度外包。这是安全外包，但差分没有保留同 P 跨时相关性。原当前 p/v/a 支持已另行严格认证，速度外包却未使用其中的当前 v/a 信息。

保存的 187 帧共 3740 个 coarse 端点中，原 deck velocity 球最小为 `0.047888063188031675 m/s`，大于 `0.035 m/s`。原两项终端法向速度收紧分别要求 `vn >= -0.05 + Dv`、`vn <= 0.02 - Dv`，必要条件是 `Dv <= 0.035`，原严格分辨门使等号也不能授予资格。`Dv` 还含 UAV 和刚体几何误差，至少不小于 deck velocity 球。因此这是保存资料所枚举 coarse 端点上的外包证书结构阻塞，不能解释成物理不可达；仅凭这3740点也不排除所有连续时刻或其他候选协议。

本次只在每个原闭 cell 内，将三个平移轴的速度误差区间与已认证 `CurrentStateTaylor.error(1,h)` 取交，再由原 `snapshot`/`state_error_balls` 重算原四球。保留：

- 原观测、噪声、丢帧、seed `1100000001`、初态、30 秒任务和原模型。
- 原所有活叶、完整 P 的 A/b、稳定 box、RHS revision、频率/幅值/乘积先验、原 query 及次序。
- 原每轴两个位置端点正负四组及完整 P 的非负上界、严格 POINT/MIX 下界、`U-L <= 1e-9` 门。
- 原固定二次 mean、位置/加速度误差、三个角通道及其全部导数、world gauge/舍入补偿。
- 原 200 cell、201 节点、H≤1、邻接 cell 球取 max、时间/误差展开、执行四球、39/42/5mm/首次接触/连续驻留门与 50ms。

速度算法不新增 anisotropic 42、consumer-derived certificate、guard 协议、配置项、依赖、控制策略或新的数值支持调用。为实际空间迁移所需的 storage evidence_root 配置另属资源 scope，不被该算法范围限制。新外包不靠重心平移、手工缩球或数值 primal 取得。

## 2. 符号、坐标、时间和适用物理类

对平移轴 `i=0,1,2`，原 strip 坐标中的真实曲线为 `f_i`。它是 NED 方向的甲板位置，扣除了第一次 body-origin 锚点的匀速 gauge；不是 COM，也不是新的 body-frame twist。共同当前时刻为 `t0`，单位秒。

已认证当前区间为 `B_i^p=[Lp,Up]`、`B_i^v=[Lv,Uv]`、`B_i^a=[La,Ua]`，单位分别 m、m/s、m/s²。原参考中心按 binary64 `L/2 + U/2` 保存为 `m_i=(mp,mv,ma)`，原二次参考及速度为：

```text
q_i(tau)  = mp + tau*mv + tau²*ma/2
q'_i(tau) = mv + tau*ma
```

原 cell `C_k=[k/200,(k+1)/200]`，`k=0..199`，端点取原 binary64 值。时域相对 Source origin，不相对 CPU 开始时间。必须逐值核 `input.origin == current_time == curve.reference`，并核当前已接纳观测时刻相同。故精确实数的 `origin-reference` 为零，`h=C_k`；不能先做绝对时间相减再把舍入差当成真实零。若今后放开该相等前提，须用向外区间计算 `(origin-reference)+C_k` 并重证年龄/覆盖，本次不支持。

`J_i` 为原物理类在完整积分域上的 `|f_i'''|` 上界，单位 m/s³，来自原 retained 叶的幅值与频率界，保持原物理 harmonic 类和频域。它不是位置 secant 的二阶曲率，也不由数值轨迹拟合。完整原 P 不变，所有原行继续参与支持证明；物理 Taylor 余项覆盖的是原物理类的真实曲线，不声称每个 McCormick 松弛点的任意 proxy 曲线都满足 J。原 physical envelope 亦使用相同物理曲率/jerk 前提。

## 3. 当前 p/v/a 的证书链

`reference_axes.current_lower/current_upper` 必须来自以下真实链，单独 metadata、`queries_accepted`、`complete` 或 `verified` 布尔不构成证书：

1. `persistent_axis.cpp::predict_bounds(current_state=true)` 对每个原活叶，在同一当前观测处实际求 `d=0,1,2`、`sign=-1,+1` 共六个支持。`basis_direction(spec,t0-spec.reference,d)` 保留物理导数 pad。实际支持和完整 current problem 均写入原 journal。
2. `verify_source.py::current_problem` 从原因果历史重建 prior、测量、乘积及稳定 box 行，核完整 A/b、样本数、cap、RHS revision，并对已消费行核当前版本。
3. `SourceVerifier.event(current_query_proof)` 先核当前版本已消费的增量 row pool，再调用原 `verify_stream.support`（完整 P 另由前一步 current_problem 重建核验）。独立 Fraction 算术核非负 λ 和单位 box 残差上界：

   `U >= lambdaᵀ b + ||q - Aᵀ lambda||_1`。

   实际消费的 sparse/dense 上界均按原规则复核。reader 独立重建六方向、当前时间和导数物理 pad，得到 `L_d=offset_d-U(-q_d)-pad_d`、`U_d=offset_d+U(+q_d)+pad_d`；只有位置项带原 offset。
4. `SourceVerifier.prediction` 要求 active、retained、current、queried 叶集合完全相等，当前轴区间精确等于所有活叶下界 min、上界 max；并独立核原 J。随后逐字段将 `input.reference_axes` 与这些预测绑定，将 input 中所有原 P 与已核 current problem 绑定。

这里的 `L_d` 是负方向严格上界转换出的安全区间下端，不是可行 primal 或 LP 最优下界。当前六次支持提供合法外包，但不声称 `U-L<=1e-9` 的最优 gap。使用合法外包推导 Taylor 无须新 LP 下界；原 global p 四组的严格 gap 门仍完整执行，不能被该区间替换或省略。

## 4. 交集公式和连续覆盖证明

记 `Ev0=B_i^v-mv`、`Ea0=B_i^a-ma`。对整个原闭 cell `h=[a,b]`，原 `CurrentStateTaylor::error(1,h)` 给出：

```text
T_i(h) = Ev0 + h*Ea0 + [-r_i,+r_i]
r_i    = J_i * max(|a|,|b|)² / 2
```

所有运算均为向外区间算术。由两次积分恒等式，任一原物理曲线满足 `f'_i(t0+tau)-q'_i(tau) ∈ T_i(h)`，对所有 `tau∈h` 同时成立。原 cell 速度外包 `S_i(h)` 也覆盖同一差，因此：

```text
V_i(h) = S_i(h) ∩ T_i(h)
       = [max(Slo,Tlo), min(Shi,Thi)]
```

两个操作数的端点已向外时，max/min 选择原端点即可；不向内 round、不 clamp 到人为目标。交集覆盖整个闭 cell，不是只验证其两个端点。保留原 cell 编号、边界、共享端点和全部未修改通道。

平移速度在 strip 坐标先取交，随后沿原 `to_world_publication` 处理：

```text
delta_v_i = strip_mean_v_i + anchor_body_v_i - world_mean_v_i
V_world_i(h) = V_i(h) + delta_v_i
```

`delta_v` 必须用原向外区间路径，保留所有 gauge 舍入误差；不能将 strip 区间直接当 world 区间。位置仍用原 `delta_p + h*delta_v`，其输入和公式均不变。world mean 及其舍入顺序保持原样。

原 `snapshot`/`state_error_balls` 从新 cell 误差重算四球。平移速度半径仍为：

```text
rho_v >= sqrt(sum_i (max(|V_world_i.lo|,|V_world_i.hi|) + 2e-10)²)
```

全部加法、平方、根号按原向外实现；姿态/角速度球公式不变。forecast 节点仍取原相邻 cell 球的 max，不能改为某一端点的较小值。deck motion envelope 继续由原函数从新已证明 cell 生成，不伪造旧速度上界身份。

## 5. 失败条件与不包含的结论

以下任一情况必须明确失败，不产出可消费的 refined Source：证书链缺失/失败、当前 P 或 RHS 版本错配、缺叶、错样本数/观测时钟/epoch/generation、mean 与原保存中心非逐值一致、cell 数量/顺序/覆盖错误、NaN/Inf、负 J、无序区间、错误坐标补回、舍入模式不符或空交集。不得通过取 hull、裁零、忽略该轴、换旧帧或丢弃叶子恢复资格。内部异常沿原 Source failure 封口，不能以 POSITION fallback 掩盖数学失败。

局部 Fraction 公式核验中，保存 frame193 的 tau0.1 原 `rho_v=0.047888063188031675`，条件性交集为约 `0.016375648924511328`，原 `rho_p=0.004155780979657836`；8 个原位置必要条件例外帧的 14 个端点均去除了已知速度标量必要条件阻塞。此计算以原 Source 证书成立为条件，尚不是新 Source 证书。`Dp/Dv` 仍含 UAV、姿态、材料速度等附加项，42 其他项及完整路径均未由这些标量证明。

frame359 的位置球仍约 7.37mm，速度收紧不能解决位置门。LP POINT/MIX 是完整 lifted P 的严格见证，也不能不经 realizability 证明就当作两条真实 harmonic 轨迹。本文不承诺新窗口、捕获或 full 成功。

## 6. 最小模块落点与数据流

选择 producer 路线，不引入 derived consumer certificate 或新的 guard 接口。

| 模块 | 限定变更 |
|---|---|
| `test/contact_observed_static_offline/sensor_source.cpp` | 复用 `CurrentStateTaylor`，在原 `g::envelope` 完成后、原 world conversion 前，对 strip publication 的三个平移 v cell 取交；调用原 snapshot 重算原输出。全部原支持事务先执行且不改。 |
| `sensor_source.hpp` / `source_test.cpp` | 若现有纯数值测试需要入口，仅暴露明确注明“输入证书由 Source/reader 另验”的小型数值变换函数；不新建通用类/配置。公开接口写中文 Doxygen。 |
| `verify_source.py` | 保持 current problem/query/原 p 四组认证，先实算原 publication，再从已核 `self.predictions` 独立 Fraction 推导交集、world residual 和原 snapshot；核 producer 保存结果。不得反用 producer 的新球证明交集。 |
| `contact_global_position_publication_offline/verify_position.py::check_snapshot` | 仅新增 `expected_errors=None` 可选参数。默认仍独立计算原 `physical.errors`；Source 显式传入它从已验完整 leaves/端点重新计算并与已验 current 支持取交的 Fraction expected。原全部成员、grid、区间 tightness、geometry、四球、任务钟/5mm 与连续 run 检查保留。 |
| 既有独立 current-state 数学 | 复用 `independent_current_state.error`/`verify_current_state_taylor`；如需薄入口，只组织原有纯算术，不导入 C++ 或 Source 求解器。 |
| `source.cmake` / 现有 CMake | 无新依赖；原 `observed_static_source_test` 增定向测试即可。若确需单独测试源，仍链接原已有库并明确列入新 build/review。 |

优先仅在 Source 局部组织新运算，避免改变其他 publication 实验的默认接口。原 `reference_axes`、完整 P 和所有 current/p-support journal 记录照旧；不新增 LP、phase 或观测。输出 schema、cell/forecast 数量保持，结果中的速度区间、相关球/motion 数值以及身份摘要可改变。新增任何字段或记录必须重新计入资源上界，不能继续假定仅数值 token 改变。

reader 的可选 expected 仅是复用原检查器的数学输入接口，不是新的证书许可。调用方必须已独立认证其来源；不能把 snapshot.axis_error/balls 回喂为 expected。Source 必须从完整原模型及已验 p 端点调用旧 `physical.errors`，再用同次 `self.predictions` 中已验当前 p/v/a/J 做 Fraction 交集；`check_snapshot` 仍检查完整原 endpoint population，默认调用者的旧行为不变。纯共享 helper 不读取 fixture 或运行 Source，固定 frame193 fixture 仅供单元测试。

## 7. Source 身份、新前缀与资源预检

producer/reader 修改改变 Source 组件身份，旧 759 项闭包、旧 `.a` SHA 和旧 prefix PASS **不得**作为新 Source 通过凭据，也不能仅更新 SHA 后沿用旧结论。旧witness版reader已实际exit0并保存数学PASS，其外层143/缺档仍保留；新版本必须另建全新 Source-only build、源/库/ELF/reader/input freeze 和同序 0..359 replay。原 `diagnostic_7/source_frames.jsonl` 中真实观测/body/previous/plant 输入逐 binary64 类型和值不变，原 P/query 与计数不变。重新运行独立 Source reader，从原因果历史完整核新结果，结果仅表示该保存输入前缀数学通过。

新前缀不是 full mission，不推进新闭环/plant，不新增 diagnostic 或 strict ledger 登记；原七行原字节与全部历史保留。通过前不得将 full launcher 进入自动队列。完整consumer的新版本必须同时具备fresh build/tests/review、新Source-prefix数学及自然生命周期、资源门和新的实际轨迹独立评价；已经完成的局部检查不代替其余条件。

资源必须在新 producer 启动前实测并形成独立 receipt：

- 保持原 persistent 96GiB、scratch 2GiB、实际 free floor 2GiB，以及并发写入、seal/fsync、构建产物和报告预留。
- 同固定输入、同 P/query/CPJ 记录数的新前缀以原 5,264,451,547 bytes 实测（约 5.264GB、4.903GiB）为基数，核算可变 result/cell/forecast/motion/receipt 数值 token 的最长有限 binary64 表示、实际 token 数/记录数、路径长度差和所有新增产物。不得把该实测字节数本身当上界。
- 原 `<7GiB` 固定layout条件已在实际producer输出被拒绝：frame263的group.math_ms从double转为精确float32，payload少4字节。原失败不改判；全部CPJ非计时字段逐bit/type同一仅说明支持业务身份，不授数学资格。当前恢复使用已占用的5,263,420,462B真实producer证据，另给reader-only最多128MiB新增量并保留16MiB receipt/各log32MiB硬cap，不重跑Source、不依赖原条件7GiB未来授权。实际占用、分区free floor和完整full/strict预算重新核算。
- 前缀、full和strict是不同用途。当前full规划32GiB、complete strict规划30GiB，依据[实际规模容量规划](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/velocity_acceptance/functional_capacity_20261108.json)及[独立复核](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/velocity_acceptance/capacity_independent_review.json)；原29.3/29.206GiB只作历史基线。新规划不是未来字节保证，仍须实际cap/分区容量准入；不得用 `<7GiB` 授权full/strict，也不得假设strict会早失败。

## 8. 构建、TDD 与可量化验收

工具链和依赖沿原已保存 configure argv：C++17、GTest/Eigen/nlohmann JSON、原区间实现、原 PX4/native/terminal 固定依赖和 Python3/NumPy/mpmath；不新增/升级依赖。RNE、禁 fast-math/FTZ/DAZ、`-ffp-contract=off` 保持原合同。

先在全新 build-only 目录写独立 Python reference 与 RED，暂不改 src：

1. 小 fixture 从真实 frame193 提取原 current p/v/a/J/mean、原 cells 与 world residual，记录原完整 input/result 的 bytes/SHA。它只是固定数学单元输入，不能代替完整 P 证书链。
2. RED：原 secant 输出的 velocity 球仍大于 .035；断言其未使用当前 v/a 外包、或不包含期望交集输出。保存真实失败命令/日志及源/fixture SHA。
3. 独立 Fraction reference 覆盖完整 cell、多项式乘积符号、J 非零、非零 origin/参考差拒绝、偏置 world residual、两个区间单侧收紧、不收紧、共享端点和空交集拒绝。此阶段不得把 reference 的局部 GREEN 称为 Source PASS。

旧 prefix 封口后才实现 producer 与 reader，随后：

- C++ 纯数学测试：frame193、非零 J/偏置及全部异常；结果包含独立有理数真界；新区间不越出旧区间；p/a/angles/mean/cell 时间逐值不变；原 world round-trip/201 节点测试保持。原 current-state 和 Source 所有旧测试通过。
- reader 污染测试：改 current U/λ/RHS/version/活叶/导数/sign/pad/J/input identity/mean/world residual/cell，均失败；伪造小球、漏 cell、空交集不得通过。新 arithmetic reference 不调用 Source、C++ 或 LP。
- 每个新支持仍沿旧查询发生：核新旧 original input/P/query/spec 的实际 binary64 内容、活叶/样本数/顺序及原 p 四组 gap；成本和失败记录完整保存，不因 postprocess 改动省略原事务。
- 新 0..359 producer 和 reader exit0，原输入逐 bit/type 相等、原 ledger SHA 不变、完整 200cell/201节点/所有原1e-9门通过，source files 在 reader 期间不变。最终 proof 必须绑定新组件版本，旧 proof 全部保留。

复现新隔离构建时，以本轮旧 `source_prefix/configure_command.json` 和 `build_command.json` 的 `argv` 为唯一参数基准，只替换新 `-B` 和 `-DACTUAL_CONTACT_RUNTIME_DIR`；原 `-S`、PX4、ACADOS/HPIPM、CMAKE_PREFIX_PATH、NORMAL_SLEW_FROZEN_INPUT、Python 和 TERMINAL_LANDING_DIR 字面保持。示例（变量先指向仓库和已封口/全新目录）：

```bash
# 此段仅在旧前缀封口、源码已按本规格审查且新资源receipt通过后执行。
python3 -B - "$OLD_PREFIX" "$NEW_PREFIX" <<'PY'
import json, pathlib, subprocess, sys
old, new = map(pathlib.Path, sys.argv[1:])
new.mkdir(exist_ok=False)
for name in ('configure_command.json', 'build_command.json'):
    saved = json.loads((old/name).read_text())
    argv = saved['argv'].copy()
    if '-B' in argv:
        argv[argv.index('-B')+1] = str(new/'integrated')
        argv = [('-DACTUAL_CONTACT_RUNTIME_DIR='+str(new/'integrated/unused_runtime'))
                if a.startswith('-DACTUAL_CONTACT_RUNTIME_DIR=') else a for a in argv]
    else:
        argv[argv.index('--build')+1] = str(new/'integrated')
    (new/name).write_text(json.dumps(dict(argv=argv,cwd=saved['cwd']),indent=2)+'\n')
    subprocess.run(argv,cwd=saved['cwd'],check=True)
PY
```

原 source replay main 逐字节复制到新 prefix 并核 SHA，保存输入只读引用不复制/改写；使用新 build 的 include/静态库 fresh 编译、链接全新 replay ELF。以旧 `compile_replay_command.json`/`link_replay_command.json` 精确 argv 为基准，替换 prefix 内部路径并保存实际 argv、环境、日志、ELF/库 SHA。运行参数仍是原保存 frames、原 contact input、新独占 replay 目录、原 `green` 模式与同 run root。reader 仍使用原 CLI 的 `--frame-directory NEW/source/frame_359 --output NEW/source/frame_359/local_receipt.json --runtime-epoch 20260923`，全部成本入真实生命周期。

完整 consumer 则用同轮保存的 full configure argv，仅替换新 build/runtime 目录，并 fresh 构建原完整 ELF、七个局部 C++ target（含新 proposed target）；按实际 target 列表记录 C++/Python 和五项 workspace 检查。交付前仍需原 ROS 工作空间命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

所有执行必须使用新独占证据目录并记录真实退出码，不能覆盖旧失败/成功材料。理论、局部算术、Source-only 前缀、完整 functional 与 strict 结论分开，只有实际独立评价完成后才能更新当前能力事实。
