# 原193方向匹配的完整行支持证书

2026-10-23，编码前冻结。唯一候选是在原完整物理多面体与原单位盒上，对实际新目标直接求非负对偶证书。旧K=6/三段原型已停止；本工作不搜索阶数、分段、噪声、域或容差，不重跑其power构造或完整源。其已封存实际控制方向仅作为固定困难查询集；替换支持算法后，使用同一冻结连续表示和全部200cell比较，不将该表示本身重新推广。

## 输入、坐标与版本

输入仅原development static至193帧（194原因果观测）及原证明日志、原power输出与275活叶。六通道x/y/z/yaw/roll/pitch，m/rad/s；归一化参数u∈[-1,1]^n，n=2或7。保留原[.1,3]频率域、物理先验、原cap/乘积约束、全部噪声、原origin/current/reference与二次mean_pva。GT不进入构造或优化。小型失败夹具、旧raw与所有旧FAIL不改。

旧journal只发表消费行，不是完整行池。按原bootstrap时的spec、initial_samples、extra构建prior与所有初始观测正负行；稳定box插在原initial_rows后，后续观测依原append次序追加。每次rhs_event按原Interval算术从当时b减已认证cap差并取min；原A和逐次舍入路径保留。产品面按该版本授权界更新。逐事件核对原已发表A/b的binary64字面身份、generation/leaf/revision、samples/row_caps；缺行、缺版本、乱序或不一致即停止，不能以当前cap一次重算替代历史版本。

## 支持与数值证书

对每个固定实际区间控制方向Q，q取区间中点，d_j=max(|Q_j.lo-q_j|,|Q_j.hi-q_j|)。直接用既有原生HPIPM ROBUST LP（maxiter=100、tol=1e-9）求max qᵀu，原完整A u≤b与box。原始状态、primal、dual和成本全部保留，不调求解器、不加正则项、不采用旧逆转置截负变换。只有status0、finite且原始dual逐项≥0才可消费，任何负乘子都显式拒绝。

任意λ≥0给出 h(q)≤bᵀλ+Σ|q_j−ΣA_ijλ_i|。因此控制方向的上界U=该式+Σd_j+原additive.hi，所有算术向外；原单位盒覆盖残差，不改变真实状态或旧球。独立读者以Fraction从实际binary64 A/b/q/λ重算该式，不调用构造器。

紧致性不能由有效性替代：独立读者从primal附近活动行选n个独立面，Fraction精确解线性系统并核全部A/b与box，得到可行u*和L=qᵀu*；无法取得可行点时记未认证，不声称紧致。逐方向报告支持gap U_support−L、残差L1、bλ、原始负乘子数。方向不确定性和additive单列，不藏入LP gap。

## 预冻验收与停止门

1. 身份：275活叶全覆盖，所有原已发表行/版本逐bit相同；每叶完整行数符合原初始/追加/box，0缺失或错误版本。任一不通过停止。
2. 首屏：先实际求原失败x非端点方向及各轴代表新方向，非负与有效证书100%；每个支持gap≤1e-7·max(1,|L|)，否则保存反例并停止此后端候选，不做完整查询或源接线。
3. 全查询：固定原39600方向全部有证，原始负乘子为0；独立紧致性门同上100%。任一失败保留完整输出和首反例，停止推广；不以有效但巨大保守支持成功。
4. 窗口：固定同一参考/原200闭cell/几何/5mm门，保存原Taylor、原始新支持及认证交集的完整区间。交集空即证书矛盾。严格改善要求最长理想连续窗口≥160ms（原110ms+至少50ms），并在50ms延迟后仍≥Tc=100ms；原实测286.453596ms延迟结果另报。改善仅必要条件，不证明由当前实际UAV状态可达。
5. 成本：记录完整重建/全部查询/聚合/连续几何/必要编码输出wall，含失败与初始化，不删慢项；开发完整路径必须≤50ms才有时限改善资格。离线oracle即使数学/窗口通过，成本超门也不能成为可采用源。源/全控制链分别计时，后续必须补真实发布/交接/命令采用时钟与可达性。

若窗口无实质改善，或完整查询发生数值/紧致性失败，停止该候选，不接全源、不做新正式cal/test、不无限搜索。候选失败不是物理不相容证明。若数学/窗口改善但成本失败，保留oracle作为紧致性参考，下一步仅解决同一已证目标的必要成本；完整源开发通过后才另冻结源资格与未见controller协议。H_s=0、未注册、完整离线目标未完成。

## 独立完整行LP发现候选（2026-10-23实现前冻结）

原native与固定double基算法首屏均终态停止，不调其配置或precision。已定位后者z/roll进入NUMERICAL并回到同一native，未解决紧致性。下一单一策略使用本机既有SciPy1.8.0/NumPy1.21.5的HiGHS dual simplex，只负责发现支持乘子，不承担安全证明：method=highs-ds，presolve=False，maxiter=100，primal/dual_feasibility_tolerance=1e-9，0次fallback，不搜索参数。

直接使用已审计完整augmented A/b（含原稳定box），bounds=[(None,None)]*n，原所有行和坐标完全不变。求min -qᵀu，λ=-ineqlin.marginals；完整原始ineqlin/lower/upper marginals、slack、status/message/nit/primal和wall都保留。任意sign翻转后λ<0或非有限、非成功状态即拒绝，不能复用旧sparse筛负函数。

生成器以实际binary64 λ在原行上按Fraction计算支持残差并向外转float，独立verify_direction从完整矩阵另算。紧致性下界仍为严格可行原binary64 primal或固定有限精确顶点；不得以LP success取代可行性。若只是数值点舍入导致不可行，应保留失败，任何新的可行witness方法须另有数学合同，不调门。

同一六首屏任一有效性/紧致性失败即停止此单一发现器，不做全查询、不换solver方法。全部通过才一次固定39600实际方向与完整连续窗口比较。原gap、160ms/50ms后100ms、50ms全成本、5mm/Tc/39/42和所有输入保持。完整控制链/源注册/可达性另验收，H_s=0。

## 当前端点证书转移（2026-10-23实现前冻结）

唯一HiGHS完整执行39600次终态：17条因原dual含极小负数而严格拒绝，其余保持；不截负、不重跑LP或修改配置。17条全部位于d0、branch0、control0，即h=0当前端点。原current_query_proof已提供同叶/同当前RHS版本的非负稀疏支持证书。这与旧原型在非端点方向对逆转置负乘子截断不同。

新组合证书规则事前限定为：所有原始valid发现结果逐字保留；若raw invalid仅因negative_dual、status0且恰为上述当前端点，才从原193同episode/axis/generation/leaf/revision的d0同sign原证书取得rows/weights。若原事件还有valid/status0/原始dual全非负的backend证书，也仅作为第二个既有证书。对每个实际q，以完整当前A/b重新计算原λ的bλ+||q−Aᵀλ||1，不要求浮点q与旧q逐位相同，残差严格补偿其差。两个既有有效证书取较小外界，原选取来源/行/权重/版本/q与旧raw全部保留；没有合格来源即FAIL。不得从新的负dual取正部，不新增LP或让无效结果伪装成有效。

该数学转移只替换参数集合的支持证明，绝不改变实际UAV/plant状态。独立读者必须从原raw另核证书来源及当前行版本，再重算残差、可行下界及原gap门；不能只信新valid标志。组合后若任一完整查询仍无有效/紧致证书，停止，不做连续窗口生产；全部过门才进入原完整200cell/延迟窗口。原HiGHS全执行仍记录FAIL，不将组合证书冒称原raw dual非负。其余门、输入和STOP保持。
