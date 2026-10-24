# 拥有不可变模型与参考重叠：逐位等价，完整26.456ms仍失败

2026-10-25，父d79fd83。[理论](../reference/CONTACT_OWNED_OVERLAP_EXECUTION.md)/[BUILD](../guides/CONTACT_OWNED_OVERLAP_EXECUTION_BUILD.md)先冻后实施；唯一新必要事务，原全部STOP/输入/失败/baseline/外置证据保留，不重测挑快样本。

Backend构造、Frame.synchronize和physical.solve增加末尾默认空owned_models参数：默认仍复制；显式aliasing强引用必须指向同一models且拥有控制块，无控制块裸别名或等值异对象拒绝。新probe把原prepare结果move进真正const Axis，两个符号owner共享不可变P，State/native/族/分解/点仍线程独占，所有原全量验证/代际清缓存/版本/时钟/失败门不变。主线程在同12owner工作期间付费计算独立原200cell参考；参考异常也先收齐所有owner前缀，已有owner失败时不因未采用预计算丢其余证据。没有QR缓存/精度/阈值/顺序调整或生产控制修改。

| 验收项 | 唯一实际结果 |
| --- | --- |
| 原输入 | SHA407112a9…ff0ca，275/P/105486物理行/box/spec/171观测/版本/噪声频域物理先验/参考保持 |
| 完整证明/位型 | 24/1100/550全过，726非计时字段/类型/binary64全同，身份SHA00a713ff…8508 |
| 原发现与证明 | upper77/native26/lower12/phase10，617负项证明，7530分解/11329试算，原负dual0 |
| 数学/几何 | 全局1e−9/连续50e−6/同cell4.992744821mm/5mm及.5mm全过 |
| 完整core | **26.455644ms>25 FAIL**，旧36.843101ms→本次单次降约28.19%，不能推分布或源资格 |
| DOM/内部 | 127.655034/154.110678ms |
| 含fsync退出/完整父 | 216.943107/264.421855ms，父450ms过 |
| 静态绑定编码fsync | 5248.502645ms全留，非源初始化资格 |
| 当前资格 | development/source/adoptable/fullgoal=false，固定组合STOP/CLI锁定 |

两隔离复制独立Fraction+80位重核全部原P/非负权重/原rhs/box残差/来源/POINT/MIX/phase、连续物理包络与几何，报告逐字节同SHAaa30f5cc027aff228f6351ce0f8eb16c89b01425618a845393cc2e2b96576d71；是同一独立读者算法复制，不称两种算法。原完整P夹具及所有原CPJ/源数据保持。

主时钟5.017820+20.190143+.177179+1.070502ms闭合；原完整baseline实际4.831875ms计在主线程重叠工作内，没有删参考或移出计时。最慢pitch负owner18.834850ms，其中Frame16.313045/Backend5.645479ms，owner外Frame2.521805ms。原有并行墙钟不可相加；core/父定义保持，DOM/所有慢owner/必要输出/进程退出均保留。仅postjoin免费仍25.385142ms>25，不能只省输出；剩余完整1.455644ms仍需解决。没有把已省复制字节数等同耗时。

两树33CTest/324GTest，新最终42Python、12旧读者模块及旧源/安全门11模块、全仓三包791零错误失败跳过通过。新增13GTest覆盖默认副本隔离/aliasing整个const拥有对象生命周期与释放、同值异对象和空控制块拒绝、2/7维完整证书/strict、新代改P清因子点及旧引用、错版锁存、非有限/陈旧乱序/CPU期限/FTZ、原solver失败不重试、physical错身份无查询。新probe完整275、坏轴保留十owner、坏参考先保留十二owner、owner/未采用参考双失败、旧默认与owned合成全非计时逐位同及完整时钟通过，真实迟到仍拒绝。

首次构建测试的两个同源行异常断言标签冲突日志保留，拆成独立行后编译/所有验证通过，不改数值方法/门限，也未重复唯一真实事务。实际前1072份源/ELF/库/input/flags/link冻结，后6056保护身份同；全部440个C++/CMake实际后无改。后置仅CLI STOP/2740B真实迟到fixture/42测试、只读源级零操作计数与本机libm身份/反汇编、文档，实际/读者全部终态。raw861966B/SHA12a1f95f4d767c71c9598fbf89e973a2e9ec1db1b6e4ce7fa579787c6b207f02、全部旧证据保留，不push/reset/clean/删除证据。

只读最终证书中至少39948次源级零邻点评估（编译器可能合并/消除libm调用，不当实际调用或时间）。本机glibc2.35的nextafter零分支构造最小次正规后用SSE乘法置denormal/underflow/inexact，不写errno。下一[异常状态等价合同](../reference/CONTACT_ZERO_NEIGHBOR_EXECUTION.md)/[BUILD](../guides/CONTACT_ZERO_NEIGHBOR_EXECUTION_BUILD.md)已在实施前冻结，尚未实现/实测：只有三状态已置且三对应异常被屏蔽、RNE/FTZDAZ合格时才允许等价整数返回；其他状态和陷阱必须原标准库，独立子进程检查SIGFPE与完整CSR/errno/x87/bit身份。不能拿操作计数授25/50ms或删除任何向外舍入。

新完整200cell窗/观测发布/交接/命令采用未执行null，旧110−假定50=60<Tc100。原因果源50ms所有初始化/更新/长失效重捕获/支持包络编码实际输出、及时可达采用、真实四态交接/NMPC/命令plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline未验收。原约5m/30s/5mm/Tc100/39或42/100iter/1e−9/接触/GT/仅离线不变，不以WAIT/拒绝COMMIT/安全退出代成功；算法失败不是物理不可行证明。
