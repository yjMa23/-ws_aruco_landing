# 完整物理行上的可行见证与连续原始支持流

2026-10-23，HEAD82c25c3之后、实现及新QR/LP执行之前冻结。承接SYSTEM §14.131；不是旧working-row、同基逆缓存或Bernstein候选的重试。原193完整物理集合、单位盒、观测/噪声/频率域/先验保持；旧源、原失败、baseline和日志不改。这里给出联合源的数值内核及必要证明合同，先做固定开发筛选；尚无新因果源或50ms资格。

## 定义、时间与不变量

归一化参数u无量纲，P_v={u:A_v u≤b_v, |u|≤1}，n=2或7。A/b为原binary64输入代表的精确实数，行ID稳定。位置m、角rad、时间s，轴x/y/z/yaw/roll/pitch。版本V=(episode,axis,generation,leaf,samples,rhs_revision,row_count,full_matrix_sha256)，因为新增观测未必增加rhs_revision。坐标/模型声明也须绑定完整spec及first/reference；不跨yaw重捕获共享状态。

原系数四支持属于更新前V；认证cap/product后才逐次向外收紧原b。current六支持及future十四支持属于更新后V。每叶全部方向完成才形成全叶并集；六轴current完成才封口本帧二次均值。future物理q可先计算，其signed offset/mean additive必须使用同帧新参考。GT、oracle点/乘子、旧逆矩阵、后验评价均不进入内核。

新方法改变求解发现路径，不能声称与旧trace的调用/失败/数值字面相同。未执行旧18查询或phase优化时明确LP_NOT_RUN及替代见证；不捏造旧status、δ ranking或耗时。旧原始trace永久保留。物理分区与全行身份、同参考完整连续窗口必须另证，非空P也不等于非线性物理系统可行。

## 每个bootstrap节点的一次因果可行候选

从原当时已接纳观测，取base原测量正行的前k列，k=2(affine)/4(harmonic)，目标为原y−offset。用现有Eigen ColPivHouseholderQR默认rank规则做一次归一化最小二乘；u的前k项取该解，其余置0。不clip、不投影、不重fit、不搜索频率/阈值。base/refined的坐标及测量q相同才复用这一个候选；两套A/b各自完整核验，不借base的可行性结论。

候选须finite、|u_j|≤1，且每一原行逐Interval计算r_i=Σ_j I(A_ij)I(u_j)−I(b_i)，全部r_i.hi≤0才标CERTIFIED_NONEMPTY。由区间包含性，精确binary64点满足全部原实数约束，故P非空；这是可核primal见证，不需要phase最优值。

任一不证，执行原固定完整phase/既有equilibrated异常回退路径，保留全部原raw/失败及耗时。可用其实际primal的前n项再做同样全行严格见证。只有原完整行非负Farkas乘子及向外残差给出严格正排空下界时才标CERTIFIED_EMPTY；不能因LS residual、数值primal或优化失败剪叶。两者均不证为UNKNOWN，开发门失败；不把未知直接retain并称原模型相同。新current源须明确停用旧nominal的δ排序依赖，或为其另付完整优化成本，不能伪造δ=0。

## 同版本连续原始支持流

每个实际新q最大化qᵀu，始终使用完整A/b和box。复用现有Session::support_primal_candidate，不另造simplex。只携带本次实际末基的n个稳定行ID；新q重新factor B、重算x=B⁻¹b_B和λ=B⁻ᵀq，重查全部A/b。若x数值可行而λ变号，则沿完整多面体相邻边作原始pivot：释放负乘子基面，d=−B⁻¹e_leave，以全行ratio test取下一阻挡面。原100次pivot/1e−9数值门不调，循环/坏基/预算均保留为发现失败，不能推物理不可行。无合法末基时沿原完整Session发现路径。

固定顺序：系数四方向按c−/c+/d−/d+；更新后每个sign按+1、−1，依次current p、tau=.13/.135/.14/.145/.15/.155/.16的d0、current v、current a，共20。不是选择更好seed或重新分段。每次fresh factor，不保存/复用B逆、旧λ或旧bound。

Session的cache取min、final_bound和clipped累计均不作为新入口接纳证书。从本次终态实际warm行再次fresh解Bᵀλ=q；仅raw λ全部finite且逐项≥0、x通过原全行/box数值门时接纳。隐式box行可以显式unitbox primitive表示，不伪造物理行号。零q直接用全零非负证书，仍记录实际输入及版本。

新证书从本次λ和原完整行独立向外计算U=bᵀλ+||q−Aᵀλ||₁，box primitive同式处理；不截负。数值primal不充已证下界。终态不合格时只允许一次实际固定完整HPIPM回退；若Session内部已经backend_attempted，该次即唯一回退，不再调用第二次。完整回退也须raw非负才用其新证书。原失败、basis/reason、raw primal/dual、时长全部保留。后端成功后的下一warm候选只从其当前行恢复并全行验证；不是转移旧证书。

## 拥有数据的必要证明及后续源边界

内核返回拥有自身数据的typed result，持有实际q/版本/行ID/λ/残差U/数值诊断/全部实际backend尝试，不晚借可突变的b。ModelDecl一次绑定静态坐标/A/extra；VersionDecl按samples和RHS声明当前cap/product/row状态；每个消费行绑定当版b。row_caps只在逐bit同质且等于event amplitude时用(cap,count)精确展开，否则保存Full vector。不能拿最后cap重建历史b。

新query必须有实际witness及全覆盖计数，不能沿用原仅1650/204582的输出节奏声称逐项独立认证。必要编码、flush、close/fsync、发布均计时；任何sidecar/队列/并行工作不能移出初始化或发布采用时钟。新trace独立验证与旧42102无损编码资格是不同任务；本模块不实现新的通用旧日志codec。

完整源后续可按叶的完整因果链并行，叶内系数→RHS→current/future顺序不变，单publisher按确定顺序消费已拥有的结果。所有工人、队列、等待、失败收集及输出均属完整成本。不能仅以12路理想均分通过50ms。原初态/30s/5mm/Tc100ms/39或42约束和实际采用/可达门保持。

## 固定开发顺序与停止门

1. 先完成单元/异常和独立读者负例；再冻结输入/工具/ELF/SHA。实现不得读取旧oracle λ/point作候选。固定支持小屏为原193六模型0/1/78/96/107/268，各完整20方向，120项；原native_roll失败夹具另保留回归，不称已被这六项覆盖。
2. 小屏120最终证书须raw非负、全行数值门及独立精确gap≤1e−7 max(1,|L|)全部通过。独立读者重新核原完整模型/方向/版本，L只能来自独立可行见证并重核全部行；旧数值primal不作L。任何失败停止本候选，不调顺序/seed/precision/阈值或补做新源/完整实验。
3. 小屏通过后一次固定全电池：冷100的544节点1088 base/refined phase、541 harmonic节点2164系数、100与193各272批1088系数、100与193各275叶5500 current/future支持；共1088 phase和15340支持。所有输入从原194因果观测/事件逐次恢复并核既有矩阵/消费行，不能用最后cap重造b。此电池是静态发现/成本筛选，不是因果源初始化实测。
4. 全电池每个phase有独立Fraction非空/排空证明、每个新支持有严格非负/残差/原紧致性。phase LS直接证成率须≥90%，否则未有足够削减原判空工作量的证据，停止。全电池数学失败即停，不追加成本配对。
5. 数学通过后仅固定三对原Session完整发现/control与新连续原始流/joint比较，顺序control/joint、joint/control、control/joint；相同完整输入、目标、必要证明schema，所有read/parse/hash/构造/实际求解及回退/证明/编码/flush/父close/fsync/子退出保留。每对joint≤80%control；不扣父轮询或择样。另要求cold100及193各自必要数学业务耗时≤450ms（以12CPU的理想37.5ms仅作必要筛选、留12.5ms其他工作预算）；此条件不是50ms资格，不免除完整源实际成本。失败即停，不换表示重跑该方法翻案。
6. 全电池通过后才进行原193同输入/二次参考/200连续cell/5mm/Tc比较，须维持≥160ms必要理想窗与假定50ms后≥110ms；所有source/上游/交接/采用实际延迟不得填零。该窗仍不证明当前状态可达或命令采用。
7. 仅上述开发门通过才接完整因果源，先固定251回归，含全部初始化/长失效重捕获/全部查询/包络/必要输出和完整链时钟，源每帧≤50ms且窗口按真实发布/交接/采用裁剪；所有超时/陈旧/失效不得采用。已见数据不转未见，独立资格/五场景/未见controller/原plant真实命令接触驻留恢复及公平矩阵随后另冻。

任何阶段失败保存反例及具体原因，算法失败非物理不可行证明。H_s=0、source/可采用命令/接触/完整goal=false保持，直到各对应全范围门真实通过。只离线，不启动SITL/Gazebo/实机命令/Land/Disarm。
