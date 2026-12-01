# 离线窗口接口与动态配对结果

## CLI 边界与冻结包搬运验证

旧 CLI 红测复现 0.08 s epoch 第 11 次 WAIT 到 0.63 s、较早 Tc=1000.4 s 在第 8 次 WAIT 后留在无可行动作的 QUERY，以及 stdout 混入 QP 状态 3 诊断。新 CLI 在 init 明确拒绝该小数时基，并允许同进程重新提交合法 init；在 1000 s 时基保留第十次真实 WAIT 后原 Task 的 RECOVER。较早 Tc 在第 8 次真实 WAIT 后调用原 Task abort，于 1000.4 s 锁存实际状态。无安全支持动作时同样锁存 ABORT。CONTACT_POINT 在 1000.3 s 的 JSON 预览保留 acados 原返回码 4 和失败理由，stderr 保留内部 QP 状态 3，stdout 通过逐行 JSON 回归。

两个独立 Release 构建通过各 3 项安全边界单测。冻结归档 SHA-256 为 `692468651288a78f93cf9a6ac13d157fd01412a306772eec88ecd5e9122d4a47`。本机全新带空格的解压目录中逐项 SHA、真实 ELF 字节、五库解析路径、两独立契约及错库和错 SHA 拒绝均通过。未验证 wlsea1 或其他主机，也未传输。真实 ELF 和 launcher 分别记录。两臂用原 runner、原场景及库各一次运行，进程退出码均 0，模型在原 1002 s deadline 双 TIMEOUT。配对 CSV 和冻结输入逐字节相等；排除会话令牌、路径、计时和新增诊断字段后，两臂各 8 条原始请求/响应与上次纠偏配对逐项相等。每臂仍为 18 条终端采用、20 条独立捕获采用和 200 个 5 ms 样本。搬运验证计 0 个新增独立样本。

[红测](../../build/contact_window_rl_interface_20261201/portable-runtime/red.log)、[隔离执行记录](../../build/contact_window_rl_interface_20261201/portable-runtime/isolated-runtime.log)、[配对比较与原证据复算](../../build/contact_window_rl_interface_20261201/portable-runtime/pair-verification.log)、[配对表](../../build/contact_window_rl_interface_20261201/portable-runtime/pair/pair.csv)、[时序图](../../build/contact_window_rl_interface_20261201/portable-runtime/pair/timeline.svg)。本机包位置及既有 SSH 取得模板见[构建指南](../guides/CONTACT_WINDOW_RL_INTERFACE_BUILD.md#冻结运行包-contact-window-offline-20261201)。

## 有限 WAIT 与原安全门纠偏

两个隔离 Release 构建均通过直接契约回归和各 3 项边界单测。旧身份版第十次 WAIT 在 1000.500 s 重现 `WAIT_ADVANCED → QUERY`；纠偏版在实际推进后由原 Task 返回 `RECOVER / finite wait deadline`，原绝对任务截止仍为 1002.000 s。封存终态带最后实际状态与时刻，query 和 execute 重读返回同一结果，显式旧时刻返回 `STALE_QUERY`。5 ms 悬停边界回归以原采样和解析比较预算验证正、负约 5e−11 m 的区间下界；单测覆盖 c=0.5 及邻点、无效值和真实一 ULP 的 slew 饱和。失败积分诊断可封存 trial、候选事件、post_dt 和失败原因，本配对没有触发该出口或子步提前驻留出口。

唯一必要复跑使用同一冻结场景 SHA、seed=0、两份生成库、Tc=1001、deadline=1002、接触模型及驻留判据。两臂实际各采用 18 条原 witness u0 及 20 条独立捕获命令，并采得 200 个连续 5 ms 样本。两臂退出码均为 0，episode 均在 1002.000 s 以 `TIMEOUT` 终止。终态重读和 execute 回放一致；逐条复核捕获命令和非时间观测与旧 pair-final 一致，严格 slew 比较通过。两臂始终无首触和受载，最后 gap 为 A 1.601166 mm / B 1.647451 mm，最大逐足切速为 A 0.176937 / B 0.179397 m/s。两种驻留均为 `NOT_OBSERVED`，首触后比较仍未取得。

原 `pair-final` CLI 源码 SHA 为 `b799dfcf4d979b2f0309adac6bc7b799a37dda10e1166feaa883aac0997e8f1a`，后续身份修正 SHA 为 `7ba6a796d741fdd4718fcdf524d7e2fe47d2b5280ea6c0b32e6caefa8e10f8fd`。本次复跑 SHA 为 `653a4ab639fd74e5bbc70022bba2d74a535765f2a6e67d5dacab196333c3a801`。新子目录保存命令、红绿回归、绑定/配置/源码标识、原始 JSONL 和终态回放。原三组配对、红测和本机收据保留。
[纠偏证据目录](../../build/contact_window_rl_interface_20261201/finite-wait-correction/)、[配对 CSV](../../build/contact_window_rl_interface_20261201/finite-wait-correction/pair/pair.csv)、[时序图](../../build/contact_window_rl_interface_20261201/finite-wait-correction/pair/timeline.svg)。

## 原配对软件与证据

两个隔离 Release 构建及同一接口回归均退出 0。回归覆盖失效四元数、真实/未来预报拒绝、首次 COMMIT 拒绝、重复 query、过期令牌、同刻甲板法向与偏置点解析速度、50 ms 真实 WAIT、确认保留和原绝对 deadline。两库进程各自以 `dladdr` 和 SHA 核验实际绑定，均使用原 `kFull` 请求。COMMIT 在两臂各采用 18 条原 witness 的 u0，覆盖 N18→N1，实际采用逐项等于 witness，首两真实周期为 approach 持令和 owner 握手。Tc 处仍记录原 RECOVER、撤销 terminal owner，之后捕获每臂有 20 条独立合成采用记录，首条承接 1000.95 s 的最后实际终端指令。

[构建、示例和接口范围](../guides/CONTACT_WINDOW_RL_INTERFACE_BUILD.md)给出复现命令。证据根为 [build/contact_window_rl_interface_20261201](../../build/contact_window_rl_interface_20261201/)。运行命令、退出码和耗时见 `*.final-build.log`、`contract-final.log`、`pair-final.log`、`trace-audit.log`。最终 CONTACT_POINT/CENTER_RELATIVE 空目录 configure 分别 0.50/0.49 s，build 26.05/26.28 s，契约 0.10/0.06 s，配对与绘图 1.38 s，记录复核 0.03 s，均退出 0。两个 episode 各自进程退出 0，模型终态均为 TIMEOUT。

工件清单包括 `source.sha256`、`linkage.sha256`、`ldd.txt`、两份原生成 manifest、`toolchain.txt`、`frozen-input.sha256`、`seed-text.sha256` 和 `pair-final/manifest.json`。本机实际使用两份已给定的生成库，尚无远端冻结版本。场景 SHA 为 `b89dd4c01a13b2ad236d38614a32139dc307ee471f896934e3fd614652be7249`，生成配置 SHA 为 `13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466`，seed=0（无随机扰动）。首轮、接线修正版和最终同案原始记录分别在 `pair/`、`pair-adoption/`、`pair-final/`。第一轮两臂于 1000.10 s 被原 owner 时间戳连续性门拒绝。修复在已实际持同值命令的 approach tick 明确记录重发采用，原阈值保留。第二项修正解决额外合格 WAIT 丢失确认的问题，保留 RED 回归，最终运行输入、场景参数、接触模型、deadline 及门槛与首轮相同。

## 冻结工况与配对

完整 Otter 90° 开发记录未随任务提供。使用解析 heave+roll，沿用原 COMBINED 幅频和相位，去除平移及 pitch，目标甲板 y 偏置 10 mm。两臂的初态、previous、参考、运动、候选 Tc=1001.000 s、原截止 1002.000 s、5 ms plant 小步和捕获策略共用配置，各自独立推进。合成 forecast 每 tick 重新生成已知运动的 1 s 预测切片。真实预测覆盖与校准均未取得。预接触时间域为 [1001,1001]，物理首触窗为空。

| 独立 plant 观测 | A CENTER_RELATIVE | B CONTACT_POINT |
|---|---:|---:|
| Tc 最小足 gap | 3.972 mm | 3.989 mm |
| deadline 最小足 gap | 1.601 mm | 1.647 mm |
| deadline 最大逐足切速 | 0.17694 m/s | 0.17940 m/s |
| 动态捕获 5 ms 样本数 | 200 | 200 |
| 首触时刻 / 足 / 左态 vn、vt | 空 | 空 |
| 反弹 / 离面 / 受载滑移 / 四足支撑建立 | 空 | 空 |
| 最长连续 quiet 样本时长 | 0 s | 0 s |
| 100 ms / 1 s 驻留 | NOT_OBSERVED / NOT_OBSERVED | NOT_OBSERVED / NOT_OBSERVED |
| 终态 | TIMEOUT | TIMEOUT |

[配对 CSV](../../build/contact_window_rl_interface_20261201/pair-final/pair.csv)、[配对 JSON](../../build/contact_window_rl_interface_20261201/pair-final/pair.json)、[时序 SVG](../../build/contact_window_rl_interface_20261201/pair-final/timeline.svg)、[原记录复算](../../build/contact_window_rl_interface_20261201/pair-final/trace-audit.json)。图中的虚线标 Tc，曲线来自实际独立模型样本。候选预测量单列在 JSONL 的 query。无首触事件，Fn/冲量事件汇总为 null。支撑样本始终为零，评价仍属有限采样，力模型属未辨识 Kelvin–Voigt 代理。

真实模型决策点每臂两次，一次仅 WAIT、一次双可行，计数各为 50%。COMMIT 内部逐 tick 执行并未额外计为调用方决策。A/B 原求解请求各 20 次，solve wall mean/max 分别 4.80/18.34 ms、6.13/34.13 ms，task wall max 20.88/37.39 ms。本次样本无 task 超 50 ms，整链实时资格未取得。

## 缺项与后续判断

两臂合格到达捕获入口并在原时限内持续反馈，但双臂超时未首触。0.1 N 预载与 35 N·s/m 阻尼对应水平零加速度近似稳态闭合速度约 2.86 mm/s。该量级与 Tc 的约 4 mm gap 和 1 s 预算构成待验证解释。捕获期间两臂还形成约 0.18 m/s 的足端切速，当前姿态续控跟随 deck roll，缺少横向速度反馈。应先在原绝对时间轴核定有界实际闭合和切向可达性，再决定独立新控制方案。不能据本对评价首触后稳定性或终端方法优劣。原逐足 gate 仍含 gap 和 vn/vt，冲击代理是等效点，首触足约束待实现。物理窗口、动态首触后捕获资格及真实预报误差覆盖仍待证。

软件局部验证可供独立本机 review。研究里程碑待 ChatGPT 评审。未提交、未推送、未远端读回。现有 Git 连接缺口仍登记，未复查联网权限。VRX 供给延期。标准 colcon 全量流程、full observed STATIC/strict、PX4/SITL/Gazebo 和实机均未运行。
