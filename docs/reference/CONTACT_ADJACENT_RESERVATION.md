# 保持预测更新后的相邻预留重表达

2026-10-15，编码前理论/I/O/构建验收合同。完整目标不变，仅离线；所有原FAIL、原请求/actual previous/实际donor、物理参数/误差球/39/42/KKT/动力学/严格raw gap/50ms及运行禁令保持。不stage/commit/push。

## 原输入证据与问题

共同约束三成本完整任务中，FULL与TRACKING的A-PRED ROLLPITCH tick289 N2各三次原初值均raw4。实际HPIPM raw2(MIN_STEP)、acados映射3，不能据此称物理不可行。原donor.path[1]直接成为当前path[0]，当前固定入口foot0的g-L分别为-0.0005546566400320002/-0.0005543328417131343；该行只依赖固定x0/当前held deck，当前控制无法改变。两个forecast虽然绝对时间/实际未来源重叠，保持预测的原点已从旧tick更新，原数值lower不能视作同一函数的下界直接搬移。

另有FULL COMBINED tick286 N5及TRACKING COMBINED tick275 N16，原raw0/KKT已收敛但严格负支撑gap门拒绝。末端最小gap处于浮点零附近；保持预测的特殊mean法向运动分支可能留下零gap lower。不能放宽严格门或用raw0/再次搜索/恢复退出替代修复。

## 相邻预留在当前held frame中的表达

仅既有use_cold_gap_reservation、variant=ZeroOrderHold、offset0及原相邻身份全部许可时生效。保持现有generation/purpose/epoch/同variant/同T/同provenance/物理参数、序号+1、时间+0.05、donor N=current N+1等守门；原warm_eligible及actual previous匹配逻辑不动。

令donor在绝对同一未来节点的已验证增广状态/控制为(z[k+1],u[k+1])，旧/新held参考分别d_old/d_new；G为原同variant约束函数。将原非认证预留重表达为：

```
delta[k,j] = G_j(z_d[k+1],u_d[k+1],d_new) - G_j(z_d[k+1],u_d[k+1],d_old)
L_seed[k,j] = max(L_current_cold[k,j], max(0,L_d[k+1,j]+delta[k,j]))
```

末端用donor最后节点/previous control及原42维variant函数同式；控制/范数等不依赖deck的行delta=0。delta是在固定原donor参考点的精确函数差，不是新候选的全域界或安全证书，不把donor控制直接植入当前解。外完整rollout/coverage仍用当前forecast真实重算。

当前第0节点纯状态行j<20或j>=36不可由当前控制改变，保留当前cold seed，不引入旧donor额外预留。控制行20..35和所有后续节点依原相邻映射。当前请求refinement的advance仍逐项非减，完全不改；跨请求/不同约束函数的seed重表达不等于降低原物理门。

对当前保持预测的未来path节点k>=1和terminal四脚gap低侧，至少使用既有kPositiveReserve=1e-7（归一化gap/.2，即20nm）。该余量仅初始化搜索；第0节点不加这一额外floor，terminal gap上界/其它行不改。它收紧零边界以避开浮点符号退化，严格raw gap>=0仍必须独立通过。所有变换/下界须有限且在原[0,1e12]域，异常明确拒绝，无候选/命令/plant推进。

## 输入输出、落点与数据边界

输入是原当前request/packet/初始球、当前cold seed、满足原身份门的私有已验证donor及其原lower；输出仍为原TerminalConstraintLowerBounds。仅修改共享ContactTerminalCandidate的保持预测seed组合，不修改生成器、成本、动力学、solver状态分类/选项/容差/重试上限、advance或外39/42/coverage/owner。无新增生产参数、公开history注入接口或依赖，默认未启用cold-gap策略的路径不变。

源仍为显式known-synthetic开发回归，不是观测全链路或未见controller测试，不提供真实安全概率。GT只保留传感器仿真/显式离线输入/独立评价用途。

## 原donor验收与防止测试替代

四条原失败各自从实际有序请求前缀重建私有binder，request/actual previous逐字节核同；不能用fresh cold或新策略改变早期donor后假称原history。仅专用测试构建定义CONTACT_ADJACENT_RESERVATION_TEST_CONTROL，harness在目标之前令新seed组合关闭、目标调用才开启；原prefix须逐项与原保存的initial/final primal/dual/lower/runtime参数/witness核同。这个开关只编译在专用诊断目标，不新增生产配置；真实全矩阵与相关回归必须不带宏、始终采用同一新实现。before旧core与after新core均用完全同一harness，before必须保留原四FAIL。

另将两份原raw0末次primal作为显式诊断输入调用原证据验证器，要求仍严格拒绝，证明没有松门；不把失败iterate作为新控制初值。目标after要求原request/previous、原私有donor下真实Bound、raw0、原KKT/动力学/严格gap及完整coverage通过、完整API<=50ms，不增加机会搜索。

另补原IMPACT COMBINED tick272的旧history回归：从已封存父矩阵实际恢复tick271/272原request/result及原source；同一测试仅在tick271保持旧seed策略、tick272启用新实现。先核tick271全部非耗时迭代/lower与原档案相同，再核tick272原request/actual previous及私有donor。这个回归不替代无开关完整48任务的实际CONTROL_PERIOD计时；父矩阵中的raw0正例不是旧54.448765ms失败记录的替代品，原超时档案不改。IMPACT专用过滤只执行该原前缀测试，严格负gap负例仍由原FULL/TRACKING两个真实拒绝iterate覆盖。

该原history首轮实际保存了新的旧策略tick271超时FAIL（52.464244ms），tick272本身24.652507ms。原tick271两次solver backend累计44.470370ms，binder额外耗时仍需约束。编码前补充一个最小所有权修正：refinement合并新attempt时，原实现从不再使用的solve.attempts复制全部诊断矩阵，再立即替换该容器；改为移动每个元素，保持顺序/全部数值/失败记录/初始化及solver调用不变，无新参数或门限。I/O仍为同一有序attempt vector，移动源在原赋值处被替换，不被任何后续计算读取。必须对同一冻结旧前缀/目标核原全部非耗时字段，并重新完成实际deadline与相关普通构建测试；不能仅因新一次计时较低而推断WCET或声称已确定全部超时根因。旧FAIL与此前完整IMPACT矩阵都单独封存，不由重跑覆盖。

独立参考由原point.nominal/variant_terminal在原donor上重算全部frame差、固定入口mask、正floor及实际lower；重建新四候选的完整轨迹/39/42/严格gap/密集coverage和保留4N谱。每个前缀请求与原实际snapshot核同；计时不与编译/压缩并行。再完成原121队列、原IMPACT完整确认、共同三组完整任务、恢复/包相关回归及文档同步。

## 构建与封存

RUN build/contact_adjacent_reservation_20261015；独立运行目录/run/user/1000/contact_adjacent_reservation_20261015。C++17/GCC11/CMake3.22/Eigen/GTest/Python/NumPy/PyYAML，固定acados43354449192aa51557abda37d1bc17d907077354及原HPIPM/BLASFEO/三个已资格库。每组库SHA须匹配原common72点preflight。输入从CONTACT_COMMON_WEIGHT_MATRIX_EVIDENCE_INDEX所指完整档案按真实member实际恢复/fsync/核SHA，不信旧RAM存在性。

所有命令/配置/env/cwd/退出码/log、源码/实际binary/对象/依赖/库及FAIL逐SHA保存。存储优先使用按SHA证明的父档案同一member引用和新delta payload，完整重建须逐成员实际恢复核验；不能把未存或未恢复的数据称已交付。原完整档案/原FAIL不回收，只在验证可恢复后回收自身重复输出。完整离线GOAL ACTIVE，接触前terminal不称着陆成功。
