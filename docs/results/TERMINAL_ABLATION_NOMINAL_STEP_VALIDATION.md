# 原消融19目标的全步求解验证

2026-10-12。理论/I/O/假设与构建已在实现前登记于[模块定义](../reference/TERMINAL_ABLATION_NOMINAL_STEP.md)和[构建说明](../guides/TERMINAL_ABLATION_NOMINAL_STEP_BUILD.md)。本轮只读复用三臂已生成库，不改模型、参数、100迭代上限、容差、默认MERIT入口、full外层42门或原失败输入。

原九raw2与18次reported>50ms合并为19个目标：FULL六个、TRACKING_ONLY八个、IMPACT_CAPTURE_ONLY五个。每目标重新建立全部原前序MERIT实际history，最后分别执行原MERIT和显式`solve(request,true)`；原完整request snapshot及真实首初值逐字节相同。未从失败末态注入初值或候选。

| 三臂 | 原目标数 | MERIT原raw2复现 | FIXED raw0/full validated | FIXED实际solve调用最大wall | SQP步数 |
|---|---:|---:|---:|---:|---:|
| FULL | 6 | 0 | 6 | 2.438145ms | 1–2 |
| TRACKING_ONLY | 8 | 4 | 8 | 3.701151ms | 1–2 |
| IMPACT_CAPTURE_ONLY | 5 | 5 | 5 | 3.823769ms | 1 |

三臂实际C++测试和独立Python重放各2/2 CTest通过，全部退出码0。随后加强的独立成本/history重放三臂均退出码0：审计356次真实history调用、324个候选状态及1798条curvature事件，最大动力学误差4.478031834231899e−11，最大成本误差7.28583859910259e−17。KKT、四元数、控制记忆、path39及完整terminal42均按原门重算；TRACKING_ONLY内部24..41关闭未影响外层检查。原MERIT九raw2仍按100迭代失败保存，其余原目标raw0；本轮没有新失败。墙钟观测没有被用来改写上轮18次迟到分类。

小证据在`build/terminal_ablation_nominal_step_20261012`，含命令实参、环境、退出码、日志SHA、38条目标结果、全部history、独立重放结果、源码快照、依赖保护SHA及归档索引。新增raw/build位于`/var/tmp/terminal_ablation_nominal_step_20261012`；必要新数据归档在`/var/tmp/terminal_ablation_nominal_step_evidence_20261012/raw_evidence.tar.gz`，SHA及逐文件检查见小证据manifest。未复制旧大模型库，原失败归档保持。

本模块没有新的plant推进，验证域仍是原nearcontact固定T输入。实际solve调用最大3.823769ms只证明该19目标接口样本，不能代替完整controller、owner、native输出和深复制的50ms采用门，也没有全域收敛或WCET保证。主任务将以相同共同source/5m初态、执行模型及50ms门分别链接三臂库，输出完整actual轨迹与独立评价；该新共同输入实验不替代这19个原目标。内层raw0而外层拒绝须保留零命令，并单列full安全门结果。

模块状态：19原目标显式全步对照已验证。共同任务资格尚待主任务数据；真实H仍0，联合EMPTY，所有SITL/在线/接触/正式采集/实机禁令保持。GOAL ACTIVE，离线阶段未ACHIEVED；没有实际接触或着陆成功证据。
