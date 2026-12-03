# 第 2 组负横滚脉冲离线预登记核查

**本次为软件预登记，T3 独审待办。原拒绝仍有效。** 阶段为 `t3-dynamic-contact-pair-2-752c8c4e1f`，原任务为 `t3-dynamic-contact-p-20261203-095404-c30625f56cd5`，时限 2700 s，基准远端提交为 `ddf1eede19c040adfcced3bafa130c4b5f612490`。第 2 组全程可达性为 `UNKNOWN`，实时资格为 `NOT_EVALUATED`。

## 原拒绝反例与规划补件

| 封存记录 | 实算或交叉绑定的身份 |
|---|---|
| 原阶段，排序紧凑 JSON | `6f6c6074ad1322ce22a7a7ac6c5529a374c7f83651776e225fa3b7b6741c33d8` |
| 原结果，移除 `result_digest` 后再按排序紧凑 JSON 计算 | `251e61e1bafb82cedf3f87c5970797ab4d56515328f53ca30b22c372a8619c3a` |
| 原送审快照，按归档文件清单和原文档重建 | `87059b438e3526b9e66d9005294c311bb51f69b142b06c5e3bc574c6bf081236` |
| 管理树接收回执，原字节 | `73d33210e52fec673756dd447e99c45fa68055cc7293be402d44ead5a6d291b4` |
| 原拒绝，排序紧凑 JSON | `b34170a4de4a35f0c94e9d79b57396a4afa9bf536235bcf400822dd5d38b4cc7` |

核对原阶段 29 条固定输入、333 项归档文件清单、原结果、回执和拒绝。原快照的唯一增量为本文档，原版 SHA-256 为 `e6360ce1f11d5e6c507658a74903125f668ac0d228fee54e6f571c72c3dea5b9`。该快照缺 Pair 2 许可描述及测试目录。将旧引用写入独立的临时夹具，夹具中缺规划原件和编码约定，复现 `BLOCKED_PLANNING_EVIDENCE_SOURCE`，两套来源均无法绑定。归档原件、原拒绝、接收回执和未提交工作保留。

补件位于管理树归档 `build/chatgpt_codex/mpc_dynamic_ab_20261203/planning-evidence/89705dccc53edc1fc8b45deda26f65102be9c067289b3242540ada2a6cae481f.json`。文件为 111009 字节，按 `json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=True, allow_nan=False).encode('utf-8')` 重编码后，全 ASCII、无尾换行且与原文件逐字节一致。原字节 SHA-256、规范 SHA-256 和签发的 `planning_evidence_sha256` 均为 `89705dccc53edc1fc8b45deda26f65102be9c067289b3242540ada2a6cae481f`。物理来源从 `context.frozen_physics.source_sha256` 取四项，首组来源从 `first_pair_supplement.sources` 取十三项。证据逐项记录保管路径或 `commit:path`、字节形式和实算摘要。规划对象内的 `context.planning_evidence_sha256` 指向第 1 组旧规划，当前补件由外层信封和原字节摘要绑定。

## 冻结来源与首组账本

两套映射的重合项逐一相等。固定 runner 从 `build/contact_dynamic_causal_pair_20261201/runner` 读取 466456 字节，SHA-256 为 `94bd9666c23d76e09732b97f4126f9f0fa07268ee498830b6aa7daba234e8ae5`。固定 adapter 从 T3 监督归档 `runtime/permit.py` 读取 15396 字节，SHA-256 为 `43dcc06620c41c0c43459d0b575af605d2a9d78200c68192f778eb11d492828a`。两者均只读。原评价器闭包从固定 source snapshot 读出，逐项比对 manifest 和离线工作树。原代理核查脚本由当时回执定位 blob，并从预登记基准提交的树读取该 blob。其 SHA-256 和历史代理核查输出分别为 `dd74e9d3d19ff9bbbbcd6334edf17afc5aadba46a8aaa9e3109a342985d71cc7` 和 `98fdd4718c91448003bdbc3d4395df6a021692a77c8199046228586a4884ee9c`。

以管理树回执定位首组交付 `4d36aee40d6bfc7286c7c00e1fed10723518aca4`，从 `/home/j/.local/share/t3-mpc-delivery` 的 Git 对象库只读核对该提交、父提交、原证据、原评价与 spec 的 blob，逐字节核对封存副本。交付提交内 A、B 压缩轨迹解包后与 T3 账本归档原字节一致。原 block 摘要 `073ff6093a841921be68b8f57ef1da53bc17bffe340c76e40222d83cd95b5469` 与补证验收 `aac0c56599c4236dea819a30318cb5726b0794c3a15798937558c7aced5c25ab` 分别保留。补证限于从已经归档的原件摘录，以及登记窗口缺项。

| 臂 | 原轨迹 SHA-256 | 原输入 SHA-256 | 实录 END |
|---|---|---|---|
| A | `97c371be5f0bbee9a836d058635d1a1783b7239c8e1c2819a2a0451faf42d7ac` | `f21de8a273e5db5408fe7d23a310cb7344cf16eb2a8d8ecc3b40300f68bf16` | 1002.000 s `ORIGINAL_DEADLINE` |
| B | `f618e1341df06910abb5f99221ff1c1e08c26c754ed42c8440ca566f240bf1d6` | `e901c488c04ad4ce9ade088429e53f45af1c7e9e90c577bc3563aba1edb61231` | 1001.800 s `FIXED_SEQUENCE_EXHAUSTED_NO_CONTACT` |

两臂的计费、结束时戳和共同执行许可摘要 `134aed4c3b3f5e60097308c0ec8d06c9ab270e16608403430c4de688dd9b228b` 与只读账本一致。当前已扣 2/6 次、余 4 次、已用 1/3 组，科研计数为 2/8。旧停点为 0/6，当时缺足号、带符号增益和可采用量。补件与实采只支持同一 seed 的合成场景离线定参。旧窗口双 `TIMEOUT`、旧固定双臂首触后反弹、已接触注入仅覆盖触后状态的结论沿用。[第 1 组预登记](T3_DYNAMIC_CONTACT_PAIR_1.md) · [旧固定因果配对](CONTACT_DYNAMIC_CAUSAL_PAIR.md)

## 第 1 组实采与第 2 组物理假设

原件的格号和足号从 0 起，轨迹行从 1 起。两臂第 123、134、145 行分别是 1001.550、1001.600、1001.650 s，身份 `SEALED_FIXED:31`、`:32`、`:33`。两臂采用与各自前一格的四分量和 `old_id` 配对。格 12 A、B 实采横滚为 −0.038495313517239546、+0.008235602884031586 rad/s，其余三分量相同，实采差 +0.04673091640127113 rad/s。格 13 B 以自身格 12 实采为前驱，恢复至 −0.03688873097732798 rad/s。第 145 行 B 最低足间隙由 A 的 1.900227 mm 升至 2.172257 mm，极差由 7.879446 mm 降至 7.262846 mm。第 167 行脚 0 从 A 的 0.549436493 mm 升至 B 的 0.824631070 mm。B 的序列耗尽时四足仍离面，最小间隙 0.278760 mm。

A 由原评价器在 1001.799901373 s 定位脚 0 安全首触，空中左态极差 9.578574 mm，1001.800 s 才采用第一条原捕获反馈。脚 0、1 受载，1001.820 s 同时卸载，1001.830 s 反弹。294 个原 quiet 采样均为假。A 的 100 ms 为 `NOT_MET`，1 s 为 `NOT_OBSERVED`，B 两项均为 `NOT_OBSERVED`。连续证书均为 `UNKNOWN`，实时资格为 `NOT_EVALUATED`。第 2 组候选考查低侧脚能否在上一个 50 ms 采用边界前安全首触，以及提前使用原捕获反馈能否补偿更大的侧间隙。

## 局部定参与采用目标

`R` 是 Hamilton wxyz 的 FRD→NED 旋转，`n` 是甲板向上 NED 单位法向。以 `p` 表示 NED 中的 COM、`p_D` 表示甲板参考点，四足间隙为 `g_i=nᵀ(p+Ra_i−p_D)`，单位 m。`config.model` 中足点减去 `r_bg=(0.02,−0.01,0.03) m` 得到 FRD 杆臂 `a_i`。四足的 `(x,y,z)` 依次为 `(−0.145,−0.122,0.197)`、`(+0.105,−0.122,0.197)`、`(−0.145,+0.142,0.197)`、`(+0.105,+0.142,0.197)` m。

同一时刻取 `d=a_i−a_j`，共有平移抵消，`g_i−g_j=nᵀRd`。求导得 `ṅᵀRd+nᵀR(ω×d)`，`ω` 是实际 FRD 角速。空中同一左态下原 rate 模型允许以新采用角速代入。若滚转实际改变 `b`，将 `ω+b e_x` 代入即得逐足间隙率的改变量 `h_i b`，其中 `h_i=(Rᵀn)·(e_x×a_i)`，单位 m/rad。甲板模型钟 `t=t_abs−1000 s`，冻结场景的 `n=(0,sinφ,−cosφ)`、`ṅ=φ̇(0,cosφ,sinφ)` 由同刻横摇解析式及其导数计算。

格 12 使用第 133 行空中左态与第 134 行新采用命令。首组封存几何的 `Rᵀn≈(0.0000274885543,0.0274896231743,−0.999622088523)`，`h_0=h_1=+0.11653843903440689`、`h_2=h_3=−0.14736179233553695 m/rad`。同刻最低为脚 0、最高为脚 3，极差 7.264133 mm，A 极差增长 +0.012332299650424955 m/s，极差增益 −0.26390023136994384 m/rad。格 14 的第 155/156 行给出独立符号参照，极差增益 −0.26386445135528297 m/rad。该格不加偏置。

只考虑格 12 的一个 50 ms 保持段。以格 15 历史 A 脚 0 的 `g0=0.0005494364932616454 m`、`v_n0=−0.011886417943131415 m/s` 为定参依据，将 `1001.750 s` 边界处的无约束空中切线目标设为 `−0.005|v_n0|`。因 `0.050 h0` 非零，方程 `g0+0.050 h0 b=−0.005|v_n0|` 给出唯一候选 `b=−0.10449231824660699 rad/s`。该切线约降低脚 0 间隙 0.608869 mm，其中 0.059432 mm 是一个旧 5 ms 步长的闭合量。首组正脉冲在格 15 实测提高脚 0 间隙 +0.275195 mm，`0.050 h0 b₁≈+0.2723 mm` 只核对正向量级。没有反向外推的误差界。

负脉冲同刻令低侧脚额外闭合约 0.01217737 m/s，高侧脚额外分离约 0.01539818 m/s。沿原同刻极值脚对，50 ms 切线相对 A **扩大极差 1.37878 mm**。应逐足重算间隙和法切速，再取极值以处理潜在换脚。4 mm 只是在四足绝对间隙均不超过 2 mm 时的必要几何条件。切线目标用于定参，无法替代成功事件、控制采用、原安全门或驻留证明，也不得用于命令穿透、接触注入或提前触发事件。

两臂预期共用 `preflight.inputs.CENTER_RELATIVE` 的空中交接、1000.950 s 前驱 `TERMINAL_U0:19`、升沉横摇、seed 0、外扰、落点、配置、评价器与 16 格基线。epoch 为 20260923，采用钟为 `1001.000+0.050i s`，固定段末端 1001.800 s，原截止 1002.000 s。格 12 A 原请求为 `[14.725105471079253, −0.038495313517239546, 0.00019759630430992488, 0.00038535298271614267]`，单位依次为 N 和 rad/s。B 的 `SEALED_FIXED:32` 候选只改横滚至 −0.14298763176384655 rad/s，相对 `SEALED_FIXED:31` 的 −0.03993591860529935 rad/s 变化约 −0.10305171315854719 rad/s。格 13 候选以 B 自身前驱恢复至 −0.03688873097732798 rad/s，步差约 +0.10609890078651855 rad/s。标称算术在原 ±1.5 rad/s box 和每格 ±0.15 rad/s slew 内，仍须通过原投影逐格核验。

## ROS-free 隔离构建与验收

验证环境为 Ubuntu 22.04，GCC 11.4、Eigen 3.4、Python 3.10.12、GNU binutils 2.38、Git 2.34.1 和 coreutils 8.32。系统依赖通过 Ubuntu Jammy 的 `apt-get install g++-11 libeigen3-dev python3 coreutils binutils git` 安装。需要当前工作树、只读管理树 T3 归档、交付 Git 对象库及固定 adapter 原件，无 ROS/PX4、网络、额外 Python 包或求解器依赖。在当前工作树根目录运行以下命令。

```bash
pair=src/aruco_precision_landing_cpp/test/t3_dynamic_contact_pair_2_offline
t3=/home/j/.devspace/worktrees/ws_aruco_landing-bfd6d961/build/chatgpt_codex
delivery=/home/j/.local/share/t3-mpc-delivery
adapter=/home/j/.local/share/t3-mpc-supervision/runtime/permit.py
scratch=$(mktemp -d /tmp/t3-pair2-verify.XXXXXX)
env -i PATH=/usr/bin:/bin LC_ALL=C TZ=UTC TMPDIR="$scratch" timeout 120s \
  bash "$pair/verify.sh" "$PWD" "$t3" "$delivery" "$adapter" "$scratch"
```

首先核验原拒绝和两套来源。运行已封存的旧验证入口，复核单周期 41 条摘要和 15 项测试、第 1 组 31 条直接摘要和 9 项测试，分别两次与旧归档比较。新 C++17 探针直接复用首组同用途入口。将两个探针源文件、`window_safety.hpp`、`terminal_nominal_model.cpp/.hpp` 和 `contact_relative_state.hpp` 复制到临时构建树。唯一 C++ 适配为以 `window_safety::project` 对四分量请求和实际前驱做投影，由 `TerminalNominalModel::pack_control` 返回向量。链接参数为 `-ffunction-sections -fdata-sections -Wl,--gc-sections`。检查 `nm -C --defined-only`，确认所链接打包符号，并拒绝 episode、plant、接触积分或求解路径。验证仅执行这类命令探针和离线 Python 检查。归档 runner 及 adapter 用于字节取证，禁止调用会构造 episode 的 runner `check` 入口。

两套独立几何复算采用四元数直接向量旋转和显式旋转矩阵，在同一左态对照四足间隙、法速与全足对差率，并含法向变化项。对存档几何和速率使用 `1e-15` 绝对容差；从历史脚 0 间隙及法速复得的脉冲用 `1e-13 rad/s` 对照，许可中固定的 JSON 数字逐值相等。线性化附带的余量仅是算术量，反向外推的误差界缺失。输出逐足变化并重新选极值；极差的切线计算与事件左态极差分别对待。格 12、14 的旧→新同刻 A 四分量零差，`forecast_available_abs_s` 均为 null，签发和载荷字段缺失，旧回归历史 B 为 `HISTORICAL_NO_FORECAST`、零回调。QUERY 的推力 17.69914614057072、17.74826774967593 N 只用于合成夹具。

唯一 `pair-permit.json` 严格匹配 `protocol.contract.required_fields`。许可描述的触前命令依赖只有冻结常数、时格、原请求与本臂实际前驱。历史足速、姿态、法向、首根、事件时间、评价器裕量、事后真值、QUERY 和新预测只用于离线对账或合成夹具，禁止进入触前命令路径。16 格双臂输出保留请求、投影、与请求和配对 A 的差、身份、本臂前驱和上下两侧 box/slew 余量。验收要求原投影和独立复算逐分量相等，仅 B 第 12 格横滚不同，格 13 恢复。隔离负例覆盖旧引用缺原件、非规范编码、错号、单位、时格、epoch、跳序、错本臂前驱、非有限、越限、其他分量改变、真值或预测依赖以及重复许可。在空白临时目录执行上述命令。单周期和首组归档输出各复现两次，新 15 项用例每次均通过。两次新输出逐字节相同，并与交付的 117 条记录逐字节相同，SHA-256 为 `93a490066a7a1f28e8ca2a9ddac634d96d8dbdae8947167a4742cef4317db82b`。[逐项证据](../../src/aruco_precision_landing_cpp/test/t3_dynamic_contact_pair_2_offline/evidence.jsonl)

任一来源、原失败反例、同刻身份、投影、许可唯一性、原门、入口、可重复性或隔离失败即具名停止交独审。需要改变 runner、控制输入、门限、原时域或许可路径时同样停止。禁止扫描参数和按测试结果调整常数。

## 另审执行许可后的证伪顺序

1. 核对格 12 的请求、投影、实采，以及格 13 以本臂实际前驱恢复。任何差异记为干预未实现。
2. 核对 B 的原评价器成功事件及空中左态。预期为低侧脚 0 或 1，并严格早于 1001.750 s 的 `ADOPT`。分别记录无触、晚触、足号不符和边界未接管。预期 B 在 1001.750 s 实际采用 `SYNTHETIC_CAPTURE:35`，比配对 A 在 1001.800 s 的 `SYNTHETIC_CAPTURE:36` 早一格。16 格投影表描述保持空中时的序列。若该边界的接管成立，格 15 实录应按原规则从固定命令切换到捕获。只根据原事件和采用实录的先后作判断。
3. 沿用原足迹、closing、`terminal42` 容差、四足法速 [−0.05, 0.02] m/s、切速上限 0.15 m/s、首足冲击门及四足原冲击代理上限 0.1 N·s、0.005 J、0.02 m/s。逐臂保留事件左态极差、逐足法切速和整段变化，单列事件代理与触后积分冲量。
4. 核查脚 2、3 是否各有正模型法力、继而四足同时受载、原截止前达 100 ms 采样 quiet。提前接管后仍仅低侧受载、卸载反弹或 quiet 不足，分别否定对应支撑环节。按原接受半步采样计算 quiet，100 ms 与 1 s 分列，覆盖不足为 `NOT_OBSERVED`，连续证明不足为 `UNKNOWN`。

成功事件沿用原切换，保持真实 `p/v/q/ω`，上一命令持续到正常采用边界，触后共用原 `KNOWN_MOTION_SYNTHETIC` 捕获。未触耗尽按原机制终止。原轨迹、实际命令、采用、事件、滑移、载荷变更、反弹、quiet 采样、覆盖、结局、重试、求解、墙时和 deadline 全部保全，状态机动作以实录为准。

窗口独审仍记录 32 条固定采用缺预测可用时间，4 条捕获只有可用时间，完整候选为 0，两类裕量均为空，名义与收紧窗口均为 `UNKNOWN`，动作 `NOT_OBSERVED`。另立窗口取证任务需要另审许可及可联结候选 ID、预测起报/目标/可用时间和载荷、独立观测及到达时刻、校准预测与执行误差集、同一轨迹在原门限下的两类裕量与实录动作。已验收缺项表沿用。[窗口和支撑数值域](CONTACT_DYNAMIC_WINDOW_SUPPORT_NUMERICAL_DOMAIN.md)

待 T3 独审离线交付后，另由授权流程完成精确同步、push 与远端 SHA 回读，再分别审查两臂执行许可。执行限归档 ROS-free 入口、每臂 30 s 墙钟、原 1 s 时域、零求解。任一原安全违规、明确不可行、中止或不确定结局封存全批。普通软件臂失败扣额并关闭该组。每次启动均计费，禁止补跑。最多 3 组、6 次启动，重规划不增额，后组需不同且经审查的依据，并先完成上组终审、同步和回读。达到停止线时只登记缺口、下一方向和所需许可。`research:precontact-roll-to-sampled-support` 当前连续未解决 1 轮。若累计 3 轮未解决，第四次尝试前回到毕设目标，列三轮新增证据和继续投入的影响，比较至少两条路线，并冻结下一任务的验收终点与停止条件。

`software:dynamic-contact-preregistration` 保留本次原阻断和同阶段修订。修订结果待 T3 独立复核，软件预登记的结果不构成任何运行许可。本次启动、episode 构造、plant 推进、接触积分、闭环、求解和计数增量均为 0。
