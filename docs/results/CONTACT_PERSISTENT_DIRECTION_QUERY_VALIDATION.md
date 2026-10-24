# 持久原状态的新方向事务：完整数学通过，串行整体成本停止

2026-10-24，27ba4d3后先冻理论/BUILD再编码。新增Axis::support_current，只接受真实当前预测已完成且样本/RHS版本/观测/完整增广P字节一致的活叶，用原槽0完成一次实际查询。追加后须重新当前预测，错版/stale/nonfinite/错误FP环境拒绝，原backend失败锁存；原raw/signed dual/数值提案及原物理行/稳定box位置显式返回。数值提案仍无严格资格，缓存/计数由真实事务改变，不增加solver profile。

Backend默认仍走原冷路径；显式existing callback才使用实际Axis，避免重新构造Support。当前完整P的WitnessBank仍独立构造和严格复验；确有下界需求时才使用原phase，不注入档案点/λ/owner。稀疏证书原ID已在稳定box坐标；物理native dual按m0位置跨过2n个box映射，原signed dual不改写。默认冷单元、原源与安全门回归保持。

唯一新联合必要试验exit0：从原194观测实际形成原100初始森林，逐帧原append/contract/current预测到193，支付全部初始化/更新/旧支持/包络/输出；未用append_many跳过中间收缩。生产者方向输入只有ID/版本/q/常数/cohort，不含档案P/点/λ/固定L；旧固定默认194未单独重跑。然后同一进程在实际持久对象上执行原132组/670义务。独立读者逐字面核36,722条原事件、194帧和275个完整当前P/坐标/版本，全部同原；不是较宽批量P或免费冷快照。

| 预冻必要门/实际成本 | 结果 |
|---|---:|
| 原275模型/132组/670义务完整数学与原120固定L | PASS；最大global gap 1.4657892954961227e−13 |
| 原行非负λ、全残差外界、当前严格点/版本 | Fraction及独立整数PASS；29 lower、12 phase点 |
| 上界事务 / 下界事务 | 121 / 29 |
| 新方向事务native支持 / phase | 1 / 12；合计13，全部付费 |
| 新事务整体≤25ms，含准备/回调/组外编码实际输出 | **93.932246ms，FAIL/STOP** |
| 原组核及Frame准备合计kernel_ms | 86.816411ms |
| 上界inclusive（含query_slot 4.501468ms） | 5.691154ms |
| 下界inclusive（含phase 6.628448ms） | 10.208181ms |
| kernel剩余 / stage在kernel之外 | 70.917076 / 7.115835ms |
| 新方向native支持inclusive | 0.472542ms |
| 行族薄QR / 实际试算 / 原始候选pivot | 8428 / 15777 / 470 |
| 原因果前缀，全部初始化/慢帧保留 | 12969.736387ms；194帧中79帧>50ms |
| 原初始化100 / 原193 through_flush | 2698.922383 / 1030.201690ms |
| 完整parent（含原前缀、新方向、压缩fsync/退出） | 13095.989017ms |

13次native仅指新增方向事务，不含也不免原前缀的全部初始化/旧支持调用；这些原调用逐事件保留并计入prefix与parent。原native物理行+隐式box和Model稳定box的表示差异显式映射，不能与旧冷配置计数当公平端到端加速。

成本来自原始已执行trace，不新跑profiler。上界、下界inclusive不可再加其子项；kernel剩余包含行族准备/QR/刷新/认证、回调编码/输出及其它开销，不能全部归因于QR或IO。原始source模型全P诊断输出和父XZ回压真实计费，不能由上述差值推未来最小必要输出源固有成本；本次不是统计加速或WCET证明，也不能凭native次数减少宣称总成本通过。

前缀是必要付费的原因果顺序重放，没有按20Hz实际交付观测；through_flush只覆盖本帧主动计算/编码/原生输出，不是观测→完整父接收或命令采用时钟。79次主动处理已超50ms，足以拒绝该配置；其余帧也不因此获得源资格。所有初始化与慢帧保留，实际控制时钟缺项未填零。

原观测时钟/参考/5mm/Tc100/物理门均保持，旧完整200cell与原帧逐值一致。此次只做670必要筛选，没有新5500/200cell联合未来窗；原110ms、假定50后60ms<Tc100、另冻160ms数学窗及不同旧源实际时钟后0保留。此次新方向整体93.93ms不作为源clock从旧窗口扣除；实际发布/交接/命令采用/原当前UAV可达性仍未接通，不能填零。固定串行持久配置STOP，入口已锁，不换槽/精度/顺序/预算重跑，不扩5500/全源/caltest；失败不是物理不可行证明。

两个最终只读完整报告逐字节同SHA4f24a7c14440603c77222243c9e014600e060eec2975ab98c29cff24d63ebcf0。actual raw.cbor.xz 24059588B/SHAaef2c6917e91288f99b868d0c1ca866b05c369506c6f887db7b1035975ba0b80。新9816B真实首组完整原P/非负证明/严格点、全局成本与原诊断字节夹具SHA16d9c311a61628d59da3bce898c24b6336fa0e9151f679d7412da22837dadd78随源码保留。

旧严格CBOR读者首次拒绝12个NaN，全部在原仿射轴d2=0、q=0、未调用backend的fallback.max_violation未使用诊断；原JSON发布会映为null。实际CBOR原字节保留，不改producer重跑。独立清单和本地bounded读者只在该精确路径/记录类型/零方向/无backend时按旧JSON语义映为null，随后仍与原事件逐值比较；Inf、physical/q/估计/界NaN、其它记录或非零查询全部拒绝。新增6异常测试与真实原字节fixture通过。**原严格CBOR格式门未因此改为通过，本次数学核验不授新wire或源资格。**

两树18 CTest/179 GTest（新11，原batch/初始化/源链133+原行族21+原demand14）、新初8/最终20 Python通过；旧persistent25/batch20/demand23/resumable26/proposal17/journal6两树通过。全仓原环境三包791/0错误/0失败/0跳过，无节点。首次重复CMake target、缺API、根nlohmann imported target缺失及严格CBOR诊断拒绝均留原日志；复用target guard和显式find_package解决构建，不改依赖。执行后C++/原数学输入未改，后置仅独立读者/小fixture/入口锁定/文档；原append保持字节同一。

下一只从NEXT进入：将原cap/RHS、持久支持前沿和必要证明输出作为完整预算事务，先核模型所有权、FP/回调/传输语义，再实现可续或隔离执行及真实50ms发布时钟。仍须原约5m/30s/5mm/Tc100/39或42/NMPC合同下观测→四态/owner/NMPC→实际命令plant接触反弹/连续驻留恢复、长失效重捕获和五场景/独立未见controller/失配非对齐/公平baseline。H0/source/adoptable/fullgoal=false；全部旧失败/冻结基准及离线禁令保持。
