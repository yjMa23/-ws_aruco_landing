# 全轴位置发布完整事务：160ms数学通过、完整成本失败

2026-10-25，起点feature/predictive-landing-window / 9df2b4e，已核HEAD/status并跳过已提交检查点，原未跟踪stream_predictions.csv保持。理论/BUILD及before-code receipt先冻后，仅新增test/contact_global_position_publication_offline；完整唯一固定193事务已终态。全部24组/1100端点/1088系数及200cell数学完成，窗口门通过；core与原owner门失败，候选 **STOP**。不重跑或调参、不接完整源/cal/controller，完整离线目标未通过。

## 实现和原约束

原input SHA407112a9d2a429ed17179c45ce7a34754bb25b77540d235d90e5ab58657ff0ca、owner SHA7f68ab1563bc4e0839de3ee885fec7dee27f4583b2ebcb128c81b04adc127021固定。原275P/105486行/unitbox/spec/171观测/噪声频域/幅值/物理先验/共同参考1009.65全部保留，不喂旧λ/基/点/当前p/v/a。仍按原12分区冷prepare Axis/Backend；每轴以全成员ID升序汇齐一个强拥有Frame，原Backend私有并单次消费，通过显式global/local映射处理原同P/q，完整P/spec/版本/参考/频域重绑，必要P复制/核验/等待均付费。最多12并发的两波固定任务（12冷准备、6全轴），没有线程参数搜索或新调度架构。复用原Frame/Backend/完整负项展开和原snapshot几何，不改共享C++、默认源或solver。

每轴仅τ0−p/+p、τ.16−p/+p四个全轴组。所有模型仍在每组的非负原行/full rhs/外向unitbox残差证书中；严格L只来自本次同P的真实Backend lower/phase，原1e−9·max(1,|L|)、100pivot、HPIPM ROBUST100iter/四1e−9保持。任一组失败锁存，不能恢复invalid Frame。四组后全部272谐波叶各±e2/±e3调用本次Frame::proposal，共1088无发现/无LP/无tight或非空资格提案；未将它们当成已经执行下一因果cap/RHS更新。

真实物理误差用原M=Aωmax²+|a_ref|、J=Aωmax³、原物理a界；前32cell每叶物理弦在原cell核端点/解析驻点，secant积分给v，随后axis并集；后168cell用本次p0/secant-v0/物理a0联合盒/J Taylor。全部外向区间/原四球/脚点5mm/200cell和同baseline完整run重新执行，不用旧界缩球。12owner时钟从各自冷准备到所属轴全部查询/系数/输出与Backend/P释放结束，含等待/汇齐复制；6轴时钟另列。主流magic、全部分区流/合并/200cell/比较输出都在core，父费用还含import/身份核验/启动/全部fsync/runner输出/退出；不只计内核。

## 唯一实际结果

两空树/全部前置回归通过、代码/ELF/全部8库与loader记录/input/map/读者/父包装器冻结后，唯一运行固定193，CPU1s/完整父3s均未触发。native与外包装器exit0表示完整数学业务结束，不能改判总开发门通过。

| 指标 | 实际 | 原必要门 / 结论 |
| --- | ---: | --- |
| 全轴组 / 端点证书 / 系数 | 24 / 1100 / 1088 | 全部完成 |
| upper / lower | 87 / 20 | 全实际记录保留 |
| native总数 | 23=11 upper native+12 phase | ≤60，通过；不是完整因果源调用数 |
| 原baseline完整连续run | [0,110ms] | 同输入/参考/时钟/物理门 |
| 本次完整连续run | [0,160ms] | ≥160ms且增50ms，通过 |
| 假定扣50ms后长度 | 110ms | 不是实际采用或可达证明 |
| 12冷准备汇齐 | 5.194145ms | 全计费 |
| 所有轴join | 63.193864ms | 全前缀已收齐 |
| core完整 | **85.295005ms** | **>25ms，FAIL** |
| 最长原owner | **62.462777ms**，axis5 owner0 | **>10.290698ms，FAIL** |
| DOM/准备前身份解析 | 150.332707ms | 独列，不当源计算免费 |
| native内部 | 235.627712ms | DOM+core，完整scope保留 |
| runner含全部fsync | 301.312180ms | 独列 |
| 完整父含内层import/全部输出/退出 | 334.442459ms | ≤450ms，通过 |

12owner完整毫秒依原映射为6.234997/6.074020/50.648897/50.643222/50.610024/6.373938/49.755028/49.722704/49.688969/62.462777/62.423586/62.419153；未删慢owner、初始化或失败。全部组过紧致性门，完整数学窗与前只读机会一致；完整费用仍FAIL，不能拿23 native或160ms代源/控制成功。主raw **1673558B/SHA42fe84cfc118f70f621d2d4528d29fc00fe26627cd83378243f343cf9ff58df7**，18个分区/轴CPJ逐记录flush，主流与全部原流实际fsync/前后散列保留。

两个同一独立Fraction+80位算法的隔离复制逐条核完整P/q/常数/负项完整展开/full rhs/box残差/严格点/全部24门、1100+1088证明及全200cell/四球/几何/连续run/全部费用。报告各156135B，逐字节同SHA **8ddbc0a8d78b92b4d2261f33572f2519d3aa6eaeaf5403ca042413d253339ed9**。独立读者20.229530793/20.245257987s包含import/输入/全部数学/必要JSON编码fsync，Popen禁止/native0；它们不是源/控制耗时。

## 费用后果与停止边界

关键axis5四组Frame.solve合计24.371208ms；即使其它工作免费仍超原owner门。只免全部Frame.solve，同次最长owner账本仍38.091569ms>10.290698。它们仅是同次反事实，不是未来时间下界/WCET；不能单独优化端点、系数或postjoin后报通过。系数全族试算共30760、完整证书认证31848（含1088初始box），逐重轴分别9400/9256/12104试算与9776/9612/12460认证；这些大于最终必须输出的1088证明，但不能据counter擅自删除业务或假定全部是耗时热点。全轴25/26/34族，已缓存每family/leaf QR；opposite_rows本就只查附近±3及四行抵消，不存在假设中的全384行扫描收益。没有测得独立系数、postjoin几何或编码的分项时间，未知保持未知。

CLI已STOP；冻结实际源/ELF/输入/库完全不改。新源全初始化/更新/长失效重捕获/新参考与cap/P/RHS/全部查询包络输出50ms仍未验收，真实观测/发布/交接/采用钟null，H_s0/source/adoptable/fullgoal=false。原193只建立预设coasting传感器里程计身份，不能把它当命令驱动原plant当前估计状态；本轮没有据此伪造可达窗、移动真实状态、预测中心替状态或近甲板起飞。算法失败非物理不可行证明。完整命令接触、反弹、连续驻留与恢复，五场景/未见controller/失配非对齐/公平baseline均待后续。

## 测试、修正与证据

两个从空目录开始的独立构建各38CTest/379GTest（14新）、实际前17新Python；原13证书363+11源/安全207=570、42旧联合需求、26旧前置读者共各638旧Python，原三包791零错误失败跳过。覆盖2/7维真实native与全P/版本/原族/非负残差、全轴支配对比、所有成员/私有强拥有/输入寿命/单次消费、deadline/陈旧/乱序/非有限/solver与phase原门、坏轴仍收齐其它轴、原cell驻点/secant/非零参考加速度/完整200cell与原几何、时钟含等待/cleanup、CPU/父超时及证据拒绝覆盖。新增25404B实际当前/未来pitch完整P/q/证明/严格点/160ms窗及成本FAIL夹具SHA5fbacd4dd1d29ef3c242f0d089869da7ee7b01f33c6d0702dc3272963ec37dfa；加入6条实际STOP/假资格/零未知钟/篡改/成本与缺义务回归后，两交付源码复制各23Python通过。原791本轮实际重跑，非引用旧日志。

首次构建缺HPIPM_PREFIX、JSON insert重载编译错误及将冷构造ready误当全P健康的测试假设失败日志保留。修正为显式原依赖、整数取值、非有限P由全轴Frame在native前拒绝；没有调数学/物理门。费用复核发现Backend/P释放原在主core计时之后，实际前已移入本轴/owner终点；待两个首次构建明确终态后才复制修正并以更新mtime重编/完整CTest/Python复核，不信旧对象。actual只运行修正后版本一次。实际后C++运行逻辑和数学读者未变，仅CLI STOP、真实夹具/测试和secant Doxygen端点区间说明（精确字面替换，声明/运行token不改，原冻结头保留）；注释变更未重复运行实测。复制源码首轮多做一次copytree被独占目标拒绝，原已完成首树逐SHA核同后继续第二树，无覆盖/删除。1403旧源码/CSV保护身份、1145冻结源码及全部原库/loader/input/map/ELF、所有失败/旧baseline/原流/外置证据保留，详见EVIDENCE_INDEX。所有作业终态，不push/reset/clean/删证据。

唯一下一入口NEXT：CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT/BUILD已代码前冻结、无审计代码/报告。先核合法的当前严格L证书覆盖、唯一最后已发布族的系数及原幅值/product收缩中性、物理函数全span支配的完整工作机会；缺未记录oracle/时序或cap前版本即unknown，不借最终winner/L预付producer，不换族/参数补门。只有全部机会门满足才另冻真正新算法，不单独推广某一块微优化或重跑本候选。原5m/30s/5mm/Tc100/39或42/solver/接触/GT与仅离线边界、全部旧STOP不变，完整GOAL ACTIVE。
