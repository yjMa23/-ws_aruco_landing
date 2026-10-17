# 共同约束下的三组终端目标对照

2026-10-15，编码前合同。完整目标要求三组权重/成本与必要消融。原TERMINAL_IMPACT_ABLATION明确TRACKING_ONLY同时移除terminal24..41，实际生成函数亦逐项为1；因此原20 full42拒绝属于正确外门负结果，不得将重加约束后通过称为旧实验修复。旧库/输入/结果/FAIL完整保留。当前新增独立的cost-only实验口径，使用原输入、执行模型和全部外门。

## I/O、假设、公式

复用原generate_terminal_impact_ablation_ocp入口，增加明确的共同terminal约束选择，默认仍为原inner消融，旧调用行为不变。FULL成本不变；TRACKING_ONLY仅把terminal residual12..14置零；IMPACT_CAPTURE_ONLY仅把stage和terminal residual0..11置零；原数值权重/物理/尺度/100iter/curvature/KKT/.05s/39及外42不改。

新口径三臂均保留canonical生成h_e（含原runtime Center/NoAtt变体映射），所以在同一runtime flags下三臂path39/terminal42完全相同。NoAtt自身37/38生成常数是另一项明确runtime消融，三臂一致，物理外42仍保留。该口径分离目标与约束，不将仿真数据称真实安全概率。

输入为原config/acados固定版本、臂名、显式共同约束选择和新空输出目录。输出带独立purpose/constraint_scope的generated库和manifest。新TRACKING库新生成；FULL与IMPACT原库仅在实际所有生成约束和成本与新canonical参考完全一致且SHA核验后复用，原模型档案不编辑。

## 构建与验收

1. 冻结原generator/qualifier、config与库SHA；实际原20末态逐行比较已加载C函数与独立物理，要求原inner mask0..23一致/24..41恒1、原lower满足而full外门拒绝，解释cache差异，不注入失败iterate。
2. 先对旧generator形成“共同约束期望”实际FAIL；再仅增加默认OFF选择、明确manifest和对应独立preflight分支。CLI未知/错scope须拒绝，不能由manifest自报定义验收口径。
3. 对新库值/Jacobian/Hessian做原canonical与有限差分检查。原full/impact库及三flags映射资格单列；原NoAtt20末态新h_e须等于原物理variant42，第27行实际值恢复，禁止常数掩盖。
4. 原121 request、actual previous、有序donor不变，使用新库真实求解/完整coverage/原50ms；保留全部原20及所有before FAIL。新结果独立列明，与原inner消融不合并。要求前轮100 Bound正例无静默丢失，原N1/276/N6必要排除及相关回归保持；任何新FAIL实报，不以首请求通过或重复搜索替代。
5. 完成共同输入/执行模型下三臂完整任务与必要消融，独立执行/计时/失败分类另验。该模块不替代观测长失效恢复、未见controller、异步时延/上游时限或真正采用命令的首次接触/驻留。

C++17/GCC11、CasADi3.6.7、原acados v0.4.0 commit43354449192aa51557abda37d1bc17d907077354与Eigen/GTest/NumPy/PyYAML不变。新生成在独立RAM目录，完整argv/env/退出码/日志/SHA在build/contact_terminal_constraint_consistency_20261015保存。源码冻结后才编译；实际测试、独立重放、相关回归、文档同步及持久封存/实际恢复必须完成。存储不足时仅按已恢复SHA回收自身成功副本，原输入/FAIL/冻结baseline不动。运行禁令及不stage/commit/push保持，完整离线GOAL ACTIVE。

## 本轮冻结输入重放的记录范围

新test-only驱动保留所有request、actual previous、初始化/最终primal、controls、完整trajectory、lower、KKT/残差、每次backend耗时与完整coverage。成功样本只省略重复的二次规模诊断矩阵，保留全部标量曲率判断；指定原ROLL首拒绝请求保留全部矩阵用于独立4N谱重建。所有新失败保留完整原始诊断，不裁剪；该策略只作用于求解完成后的导出副本，不修改solver、私有witness或计时边界。对应retention文件逐请求记录，独立报告明确哪些事件重建了完整矩阵，不将其外推全部事件。

目标20由原raw0及两类拒绝原因的逐项清单和SHA选择，不以场景近似；从原121有序输入的完整实际历史提取（donor按新实验真实产生并依原actual previous匹配门，不能声称与旧库donor数值逐比特相同）。不能fresh cold替代有前缀的请求。首版按场景选择误含14前缀，计数FAIL保留，其34个独立cold采集不作验收。修正后仅执行完整121有序队列，禁止覆盖首版输出。前轮100个实际Bound正例必须保持；原21负例新结果完整分类，不预设全为可行。

独立重放区分未获准的历史backend尝试和最终witness：原cold raw4后按既有规则清历史、生成同请求制动初值并raw0的记录，前次raw4的负约束应作为失败证据保留，不能要求其通过获准候选门。独立脚本仍计算每个尝试的path/terminal减submitted lower最小值；所有raw0尝试和最终raw0继续强制原1e-8，非零历史只记录且不得为最后获准尝试。全部连续coverage和实际candidate门不变。这是导出重放语义修正，不新增求解/搜索或放宽控制门。
