# 接触候选的顺序余量预留

入口纯状态行的当前修正规则见[按实际未满足通道构造非减预留](CONTACT_CAUSAL_RESERVATION.md)：第0节点纯状态coverage超过既有预留余量时保持当前lower，其余仍用下述原式；旧验证记录保持原源码与FAIL，不作追溯改写。

2026-10-12，编码前冻结。范围：已知合成输入的离线候选构造；不授权在线控制或接触。

## 问题、输入与输出

连续恢复原10个请求的真实backend均raw0，但原完整coverage拒绝：path最低−0.000667、terminal最低−0.134627。名义可行解没有为执行/预测球预留足够余量。原输入见`build/contact_recovery_handover_20261011/recommit_failure_inputs.json`，不改变其state、previous、packet、误差、reference、固定T或原验收门。

复用COM x10、augmented z14、thrust N/body-FRD rate rad/s、NED/甲板up、同epoch绝对时间和原RK4。输入是原完整ContactTerminalCandidateInput以及实例私有实际求解结果；输出仍只由原binder产生witness，不提供外部candidate晋升入口。GT只用于明确合成离线输入和独立评价。

## 算法与公式

先运行原名义solve与原dense rollout/coverage。已经可行的请求保持原行为。仅对合法、完整、不可行coverage进行最多4次顺序约束构造；4是冻结的有限开发工作量预算，不是收敛或安全保证。

设原nominal path39为h_k，terminal42为g_N；原coverage每dense cell下界为b_j，terminal下界为c。每个coarse hold内逐项取B_k=min_j b_j。第i次候选给出局部所需扣量D_k=h_k−B_k，E=g_N−c。下次OCP下界更新为：

```
L_k(next) = max(L_k, 0, D_k + eta)
L_N(next) = max(L_N, 0, E + eta)
eta = 1e-7
h_k >= L_k, g_N >= L_N
```

eta沿用原独立候选KKT预算的数量级，为新的严格正余量预留，不修改KKT、dynamics、coverage或原1s开发门。逐项max只收紧OCP。位置/速度/姿态/冲击的D/E由已验证点集合、执行球传播和连续coverage真实计算，包含同hold前一采用控制与控制误差。终端仍用z_N.previous_control。所有原物理参数、代价、54参数ABI、生成模型/导数、EXACT/cond0/PROJECT/统一曲率guard保持。

D/E依赖当前候选，**不是全域robust OCP证明**。新的真实solve必须重新通过同请求名义validation和原完整coverage；只凭预留边界或raw0绝不绑定。任一非法/非有限、原solve失败、原coverage结构失败、4次耗尽、累计1s超时都拒绝并清history；无命令、无plant推进。同请求的顺序迭代因序号/时刻不相邻而按原合同cold初始化；仅真实已验证history可供下一相邻请求移位，禁止使用诊断末态。异常不转换成fallback。

## 最小接口调整与独立资格

NEXT中的已验证模块作为依赖复用。原API没有设置正约束下界的入口，因此新增solver下界重载与binder的显式standalone构建开关；不重写既有数学、状态机、guard、rollout或coverage。默认开关OFF，默认GN/guard OFF和冻结对比基线不动。下界入口拒绝任何负值/NaN/Inf/超过1e12，清history；每个普通solve显式恢复原零下界，防止上次预留污染。成功下界solve沿用原history身份合同，任一binder拒绝仍clear。实际attempt另存提交下界，原binary请求schema不改。

首轮完整协议在1001.1再次raw非成功，原17例和重新采用1命令虽通过，完整固定T不通过。证据保留于新RUN的standalone及before_history_fix。新接口此前无条件丢弃成功history，使相邻请求cold；在相同输入/solver/门上修正该生命周期，不重放或输入失败iterate。独立固定T全时段门补齐后方可报告闭环通过。

适用域只限明确合成full variant。必须运行：冻结10请求逐值身份核验；独立NumPy重算D/E及逐项max；负/非有限边界、普通solve恢复零、cold/reset/history、错误source/大球不放宽；原fixed ROLLPITCH/HEAVE、六场景/消融/历史回归；原连续恢复重新COMMIT真实采用和完整时段；独立连续plant/点/native评价。保留既有native double、baseline reset/fresh和50ms失败。数学或precontact通过不等于碰撞/反弹、PX4或安全概率通过。

## 同请求已验证primal初始化合同（编码前补充）

第二轮保留相邻成功history后，1001.1的名义solve已成功，但下界重求解仍cold失败；完整T门exit8保留。原constant previous冷初值远离刚求得的同请求名义可行轨迹。新增且只限下界重求解：实例私有history必须与完整当前请求逐值一致（x0/previous/physical/variant、全部21节点及时间、epoch/provenance/clock/seq/T），才可使用该**真实已验证candidate**的u[k]、从原x0重新RK4生成primal；dual reset，绝不输入诊断末态。它是同请求primal初始化，单独标记；不是相邻warm，不伪称cold常值。不同请求继续原warm/cold合同。失败依旧清history、零命令/推进。

独立验证须逐项确认actual submitted u等于本请求前一actual validated solve的u、z由原x0 reroll；不同seq/state/source/variant不进入该分支。完整固定T门和原数值门均不变。

## 显式候选构造策略（编码前补充）

新profile对旧binder全部调用统一启用时，原conservative-roll拒绝测试被新合法候选救援，原large-ball拒绝状态亦改变。两例FAIL原日志/XML保留，不删除或改变冻结测试。候选输入新增reserve_constraint_margins，默认false；只有显式true且standalone构建ON才运行新算法。原task只复制输入，原21节点/packet/误差/T/物理信息不变。新测试target明确启用其输入构造策略，旧tests与旧目标继续false；该开关是proposed/冻结candidate construction的明确对照，不绕过coverage。

原10请求同时运行false与true，前者保持原拒绝，后者必须在相同数据和原全部门上Bound。新大球true也须拒绝并清history；测试fixture只增加新target专用显式输入标记，旧构造值/默认行为不改。
