# 共同执行模型下的终端tracking/impact消融

更新：2026-10-12。本文在新的共同任务实际运行前冻结I/O与验收。原1s消融、原九raw2/18 solve超时、原一般机会15完整超时和全部历史FAIL保持。

## 问题、输入和假设

只执行ROS-free离线实验，不触发SITL、在线接管、动态真实接触、正式采集或实机。共同输入复用`CONTACT_OFFLINE_CHAIN_EXECUTION.md`的原8方法×6场景：相同5m COM初态、原姿态/hover控制、NED/s/N物理单位、33个原物理参数、相同600个完整预测packet/场景。预测是显式known-synthetic输入而非观测校准资格；.0001四渠道及.001N/.0001radps误差不改变。相同Rule接近、owner、20ms真实缓存切换、独立POSITION恢复governor、.05s ZOH/.005s独立plant评价、30s有限预算。生成全部20个原可信端点，较长时域优先，pending次tick实际重算且COMMIT固定绝对T。

三次隔离构建链接已有独立preflight通过的FULL、TRACKING_ONLY、IMPACT_CAPTURE_ONLY模型库。canonical生成脚本、原codegen参数与冻结baseline均不改。TRACKING_ONLY保留tracking/effort/slew，移除inner impact/capture cost及terminal24..41；IMPACT_CAPTURE_ONLY移除stage/terminal首12 tracking objective，保留effort/slew、impact/capture objective与full inner42。它们始终经过同一外层原path39/terminal42、KKT/curvature/coverage/owner/deadline校验。外层拒绝是实际消融结果，不删除捕获门；因此TRACKING_ONLY是inner模型消融并有共同外层安全筛选，不是假称纯tracking无约束的安全控制器。

新的名义FIXED alpha1与同请求已验证primal收紧策略只改变求解策略；100迭代上限/容差/模型/Hessian/运行门不变。variant reservation扩展须独立模块和原full回归通过；未通过前不开始新的共同矩阵。

## 输出与成功标准

每臂完整48行实际停止metrics及每小步x/u/old/path39/terminal42/gap/normal/tangent/接触点p-v-R-omega误差、raw native请求、所有未采用请求/候选、窗口/owner/恢复/失败分类、原碰撞trial、命令链和完整计时。计时从每周期控制输入直到采用前校验/小记录/不可变diagnostic深复制结束；每次ADOPTION_DEADLINE_REJECTED仍计入统计。完整period/window/solver/backend分别给count/mean/P95/P99/max/>50ms；任务后大JSON导出单列。

独立Python不得调用tested solver/native/plant：核对共同源、33参数、COM→B、native float历史、RK4/exact ZOH、39/42、候选动力学、参考姿态积分、恢复约束/连续几何数值下界与原门。三臂每一共同源必须与原封存逐字节相同；三冻结baseline全部native/actual/trial必须逐字节相同。构建和每个实际/独立命令记录argv/env/退出码/log SHA；每臂精确源码/编译依赖/库SHA和原FAIL保留。

数值资格=所有实际已采用候选来自原完整校验，没有raw2或未经资格primal晋升；完整实时有限样本资格=整个共同API零>50ms，不能用子solver通过代替。物理全链资格还需要观测联合校准/执行残差/一般窗口与完整接触评价，本矩阵不代替它们。真实可信时域H=0。gap≤0前停止、actual_touchdown=false、landing_success=null，接触前T或恢复checkpoint均不称着陆成功，禁止计算真实false-safe/landing/rebound/settle率。失败臂仍完整交付并保持FAIL。

## 构建与验证

复用`test/contact_common_mission_offline`，分别以`TERMINAL_LANDING_DIR`指定三个已封存模型库，其余相同Release/compile_commands/明确offline选项。先实际CommonContactMission，再独立`contact_common_mission_reference_py`，不要求其他FULL模型oracle在不同消融库下假PASS。最终源码需另建原canonical库的相关回归与安全纯C++包检查。复现命令在`TERMINAL_NMPC_OFFLINE_BUILD.md`新增节及RUN的configure/build/suite/reference result中保存。

## 冷gap seed的另组共同执行协议（实施前）

在三臂144组原结果之后，另一个新目录只链接canonical FULL库、保持原48输入与完整20端点。新增默认OFF test-only `CONTACT_COMMON_COLD_GAP_RESERVATION`，仅method5 Center设原新 `use_cold_gap_reservation=true`；其他方法与3个baseline均false。必须reservation build与nominal FIXED显式ON。实际输入/门/4refinement/centerxyz/epoch/T不改；cold seed只为求解器严格gap提供非certifying初始化，每次最终witness仍来自实际solve和原full coverage。invalid组合configure须拒绝；原三臂/原5CP N20 FAIL不覆盖。先等[模块](CONTACT_COLD_GAP_RESERVATION.md)实际与独立资格，再运行整个48共同链、独立评价、逐字节对照baseline与common source，完整50ms单列；模块≤50ms不称全周期通过。

## 合格相邻history保持后的另组共同执行协议

在原cold V1的五N17 raw4实际请求与真实N20→N18历史先独立复现后，仅移除cold分支的无条件solver reset，沿原warm_eligible与当前lower全门重新积分/验证合法shifted donor；不新增第二flag、不用failed primal。此组仍原FULL库/同48源/同cold ON、原20T/4refine/owner/门。storage不足时仅新的cases用tmpfs存放，原数据不动，小记录/深复制仍完整计时；采样不宣称与原disk热记录I/O环境同一，也不推WCET。全部newraw先独立重放，再压缩到persistent /var/tmp archive并逐文件SHA验证，保留tmpfs记录至完成与以后恢复。运行/配置/退出码/源/原新FAIL/存储合同另RUN `contact_seeded_history_common_20261012`。
