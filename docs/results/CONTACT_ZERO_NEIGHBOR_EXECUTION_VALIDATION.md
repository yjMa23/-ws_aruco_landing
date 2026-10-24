# 零邻点异常等价候选：数学同一但完整成本失败，默认未推广

2026-10-25，父3848039。[理论](../reference/CONTACT_ZERO_NEIGHBOR_EXECUTION.md)/[BUILD](../guides/CONTACT_ZERO_NEIGHBOR_EXECUTION_BUILD.md)先冻后实现。唯一完整实测，没有重跑原26.455644ms执行挑快样本，也没有改任何条件/掩码/线程/安排/门限补测。

仅fixed x86_64/glibc2.35的零输入，三状态DE/UF/precision已置且对应异常都已屏蔽、RNE/FTZDAZ满足原合同，才返回与原nextafter完全相同的最小次正规位型。其他状态/边界/非零次正规/非有限仍原标准库。直接真实libm调用对照全部64状态/四舍入/FTZDAZ/符号方向/errno，比较完整CSR和从同一初始环境开始的x87控制/状态及位型通过；隔离子进程分别取消三屏蔽位，原调用和新调用均SIGFPE，无core文件。此前已置状态不能使未屏蔽陷阱被消去。

| 验收项 | 唯一实际结果 |
| --- | --- |
| 原完整输入 | SHA407112a9…ff0ca，275/P/105486行/box/spec/171观测/版本/噪声频域物理先验/旧参考保持 |
| 原义务与逐位同 | 24/1100/550全过，726非计时字段/类型/binary64同SHA00a713ff…8508 |
| 原发现与证明 | upper77/native26/lower12/phase10，617负项证明，7530分解/11329试算，原负dual0 |
| 数学/物理 | 原1e−9/连续50e−6/同cell4.992744821mm及5mm/.5mm保持 |
| 完整core | **27.268933ms>25 FAIL**，未显示相对原26.455644ms的完整改善；不据一次差异推平均性能 |
| DOM/内部 | 127.844480/155.113413ms |
| 含fsync退出/完整父 | 216.406001/264.214595ms，父450ms门过 |
| 静态绑定/编码fsync | 5197.114291ms全留，不是源初始化资格 |
| 当前资格 | development/source/adoptable/fullgoal=false，固定候选STOP/CLI锁定 |

两复制独立Fraction+80位重核全部当前P/非负权重/全rhs/box残差/版本来源、POINT/MIX/native/连续物理包络及几何，报告逐字节同SHA1062081ca02d089a67c0adc003c7857e0c33b0106eba3bf8c6924691b16491a3；同一独立读者算法的隔离复制，不称两种算法。raw861966B/SHAa42469efe4c4fb2438d0e8f0cf0447d00bd900f31fefd660fcfc2ae8009cdb7f完整保留。

主时钟4.679648+21.403781+.119769+1.065735ms闭合，最慢pitch负19.338529ms/Frame16.608077/Backend5.855001/native2.613129/owner外Frame2.730452ms。所有初始化/慢owner/主线程参考/必要输出和父导入DOM/fsync退出保留，并行耗时不相加。没有采样原语实际调用/CSR命中/单项耗时，因此不能把差异归因于某一分支或断言原语平均更慢。确定的失败是完整预算与完整收益未实现；源级39948次零评估不等于编译后libm调用，更不等于时间收益。停止该方向，不继续调掩码/条件/平台/排序/精度或做微基准翻案，失败非物理不可行证明。

失败后只增加编译域隔离：CONTACT_ZERO_NEIGHBOR_EXPERIMENT仅由本实验根CMake显式定义，候选条件体/掩码/数值操作完全不改。重编后两树实验probe ELF逐字节同原冻结实测，开发test ELF也同；隔离test包含其绝对源路径，以同源和实际测试核验，不能拿它与开发test直接比整体SHA。默认没有该宏，默认neighbor生成汇编与3848039逐字节同；另在新空目录按原owned根（无实验宏）构建，整个owned_overlap_probe ELF也与3848039原冻结程序逐字节同，四个原核心测试程序通过，未回放真实输入。故无收益零候选没有推广到默认路径。

两树34CTest/327GTest、新最终47Python、13旧读者模块及旧源安全门11模块、全仓三包791零错误失败跳过通过。隔离编译后重新通过全部34/327；默认额外FPU三测试及原核心四程序通过。覆盖全CSR/errno/x87/位型及SIGFPE、原normal全部指数/随机位型/非有限、2/7维证书/错版/陈旧乱序/FTZ/solver失败/超时/拥有生命周期/坏参考十二前缀及双失败、真实迟到/删慢owner/STOP。初次辅助ELF比较对隔离test断言过强的诊断保留并改为对应源码/测试和正确probe身份，不改数学/性能门或重跑实测。

1079源/ELF/库/input/flags/link含本机libm执行前冻结，后7304保护身份同。443个C++/CMake中实际后仅interval.hpp/CMakeLists.txt的实验域隔离及说明改变，实验probe身份同且默认程序恢复原样；其余441文件逐字节同。后置另有STOP/2856B真实迟到fixture/47测试/默认构建与只读已编译分配证据/文档。全部实际/读者/测试已终态，原输入/失败/冻结baseline/外置证据保持，不push/reset/clean/删证据。

下一[临时工作区合同](../reference/CONTACT_SUPPORT_WORKSPACE_EXECUTION.md)/[BUILD](../guides/CONTACT_SUPPORT_WORKSPACE_EXECUTION_BUILD.md)已实施前冻结，尚未代码/实测。原3848039编译score确有operator new/memmove/delete，原1100初始化和9610已成功负族试算至少10710次进入该非空残差分配。下一只保留所有数学次序，用7槽残差和复用原candidate/Expansion、仅赢家持独立副本，避免逐试算容器分配；该分配请求证据不等于耗时或25ms承诺。必须新旧单元/异常/所有权/时钟/两树构建/791及唯一完整原门和726逐位同，不调容量/容器/Eigen/门重测，不启用本失败零宏。

新完整200cell窗/观测发布/交接/命令采用未执行null，旧110−假定50=60<Tc100。原因果全源50ms全部初始化/更新/长失效重捕获/支持包络编码实际输出、及时可达采用窗、真实命令四态交接/NMPC/原plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍未验收。原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/物理接触/GT/仅离线保持，不以WAIT/拒绝COMMIT/安全退出代成功。
