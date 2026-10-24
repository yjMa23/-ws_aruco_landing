# 原支持试算临时工作区复用的逐位等价执行合同

2026-10-25，零邻点固定候选完整27.268933ms>25停止后、编码前冻结。失败零原语仅实验构建启用，当前默认邻点生成汇编与3848039相同。新候选沿原拥有/参考重叠，不调QR/族/叶次序/精度/线程/重叠安排、原P/q/rhs/box、误差球或门限，只减少每次试算的动态容器分配。

## 已核实的原必要工作

3848039原frozen owned_overlap_probe中score符号0x618e0、大小0x232，反汇编0x61962调用operator new、0x6198c调用memmove、0x61adc调用operator delete；它复制q.q到临时vector残差。Frame已全量验证n为2/7且q长度匹配，所以score的该分配非空。原1100查询初始化各调用一次，另9610次实际负族试算全部完成展开且0拒绝，至少10710次进入score。该明确机器分配请求与源级次数绑定，但不是耗时下界/性能承诺；不能把它推广为其他临时容器的实际分配次数。

## 有限最小变换

1. score内部用固定7个double的stack array承载残差，只拷贝并遍历前n项。原常数midpoint、每原行rhs累加、每列减法、最后绝对值累加顺序保持；不得求和额外未用零、重排/合并浮点算式或改变数值选优。
2. 每Frame.solve组内复用一个原有candidate vector（预留n），每族lambda仍沿原Eigen动态QR/乘积/三角求解，不改Eigen类型/分解缓存。candidate.assign只复制原lambda位型；正项直接只读原f.ids，不再先深复制行索引。
3. 原expand_rows增加显式输出复用重载；原三参数返回接口以新鲜Expansion调用同一实现，旧行为保持。输出进入即valid=false，非别名正常入口清空旧rows/weights，unsupported/overflow输出无效且空；坏输入/别名抛invalid_argument，不得把旧valid拿来用。固定21槽按原顺序加权、排序、全rhs和残差不变；复用输出的容量，不复制算法或改精确反向/四行身份。
4. Frame复用一个Expansion输出（最多21项）。试算只用原candidate或expanded rows/weights的只读引用。仅数值score严格改善时，复制原行/权重进相应CachedQuery拥有向量，负项才复制原signed lambda，正项清空signed_weights；非赢家不再复制signed向量。下一试算可覆盖scratch，但缓存/证书持有独立副本，不能留下引用、陈旧内容或跨leaf/版本共享数值赢家。

全部原候选比较/计数、最终certify逐步向外、nonnegative/全原rhs/box残差、严格POINT/MIX/native来源、版本/CPU/观测/失败锁存保持；新的generation仍清全部旧族/分解/点。只改变内存承载和分配/复制，不省数学操作、原行验证或现场发现。默认原eigeneager/deferred/initial/completed路径都必须旧回归，生产控制和solver不改；新源码不会启用失败零实验宏。

## 验收与停止

先测重载与旧接口在2/7维/21槽边界逐位相同、重复行累加/正零负零、支持失败/溢出/坏shape/非有限/别名进入失效、失败后再次复用无陈旧输出；CachedQuery独立拥有、正负族切换、两组/新generation改P、错版/陈旧乱序/FTZ/solver失败/超时、完整275/坏轴/参考失败前缀、所有旧源/安全门。两树空复制构建和全仓791必须过。可在单位作用域用分配计数验证预留容量的连续复用不再申请rows/weights存储，但该计数不是源耗时或代替完整门。

冻结源/ELF/库/input/flags及所有旧保护身份后唯一新必要事务。原input SHA407112a9…ff0ca、275/P/105486行/spec/171观测/版本/噪声频域物理先验/旧参考、origin1009.65/[155,160]ms、12owner/24/1100/550保持；原726全部非计时字段/类型/binary64同，包括617负项证明、upper77/native26/lower12/phase10、7530分解/11329试算、native/raw/strict/物理包络/完整200cell参考。原1e−9/连续50e−6/5mm/.5mm、upper129/native30、完整core25ms/父450ms、CPU1s父3s不变，两个隔离复制Fraction+80位报告一致。

任一逐位/数学/物理/调用减少/完整成本失败即STOP本组合，不调容量/容器/Eigen类型/顺序/线程/安排/精度/门限重测，不再沿未测热点做无限微优化；保存具体输入/完整反例和实际分区，算法失败非物理不可行证明。当前最好完整核心26.455644ms仍未过25，新分配消除是否足够未知，只能一次全工作量实测判定；不拿分配数/微基准、删初始化/慢帧/输出授通过，不接完整源/cal/controller。

必要开发通过后才另冻完整六轴200cell新窗及延迟可用长度。原因果源50ms全部初始化/更新/长失效重捕获/支持包络编码实际输出、实际交接采用/可达性、原约5m/30s/5mm/Tc100/39或42/solver/接触/GT合同和真实命令plant接触反弹连续驻留恢复、五场景/独立未见controller/失配非对齐/公平baseline仍独立验收。旧110−假定50=60<Tc100，新完整窗/发布交接采用未执行null，source/adoptable/fullgoal=false，仅离线不SITL/Gazebo/在线/实机/Land/Disarm，不push/reset/clean/删证据，不以WAIT/拒绝COMMIT/安全退出代成功。

## 当前验收状态

原有限组合已实现并完成唯一完整执行，726非计时字段/类型/binary64及原数学/几何同一，但core25.346905ms>25失败并STOP/CLI锁定，不调容量/容器/Eigen/顺序/线程/安排/精度/门重测。两树34CTest/332GTest、最终47Python、13旧读者/11旧源安全门及全仓791全过；编译score确认原残差堆分配已去除，仍不能授成本资格。完整原始失败/2764B夹具及输入/冻结baseline保留，见[验证](../results/CONTACT_SUPPORT_WORKSPACE_EXECUTION_VALIDATION.md)。停止这条微优化路线，下一只先冻[原因果工作需求审计](CONTACT_CAUSAL_WORK_REQUIREMENT_AUDIT.md)，尚未实现/执行，不接完整源/cal/controller。
