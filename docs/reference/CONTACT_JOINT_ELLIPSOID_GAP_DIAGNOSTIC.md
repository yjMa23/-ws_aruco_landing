# 开发联合椭球的理想脚点gap诊断

该模块只评价已冻结候选，不改模型、噪声、旧误差球或原约束。输入为原development的C++相对预测、12维proxy S及独立GT误差e；必须先通过不读GT的完整数学/输入重放。误差顺序为[位置、速度、Log(R_hatᵀR_true)、相对角速度]，都与候选shape坐标一致。全体已评价点的`q_dev=max sqrt(eᵀS⁻¹e)`仅是开发拟合诊断，不能当独立校准/覆盖或输入controller；后续正式cal/test另冻，旧500例不读。

原四足body位置为(±.125,±.132,.227)m。令理想无人机均值相对预测甲板完全对齐且无执行误差，使每足名义gap g=.005m。原terminal42要求0.. .01m，门不变。名义deck-up旋转R下，deck均值坐标内的足点为`z_i=(±.125,∓.132,g)`。真实甲板平移误差δp在coasting body表达，右姿态误差η使真实R=R_hat Exp(η)。真实gap为

`G_i=(Exp(η) ez)ᵀ(z_i−R_hatᵀδp)`。

一阶误差行h_i的位置块为−R_hat ez、姿态块为ez×z_i，其余0。联合椭球eᵀS⁻¹e≤q²的一阶支持为q sqrt(h_iᵀS h_i)，无需把相关状态变成独立球乘积。

由指数旋转积分余项，`|Exp(η)ez−ez−η×ez|≤|η|²/2`且`|Exp(η)ez−ez|≤|η|`。令P=q sqrt(λmax(S_pp))、Θ=q sqrt(λmax(S_ηη))，则

`|G_i−g|≤B_i=q sqrt(h_iᵀS h_i)+|z_i| Θ²/2+Θ P`。

这是对整个椭球的充分外界，包含平移/姿态乘积余项，不是仅线性化；不会把未通过称物理不可能。只有全部B_i<原.005才给`ideal_gap_possible_under_q_dev`，仍不表示可达窗口、执行/冲击/驻留资格。报告另按原30s任务预算过滤，不延长任务；不以多个不连续点冒称连续窗口，21格诊断不自动给格间资格。

实现前冻结本理论/构建、原几何/42约束源码、模型原数据/二进制与不读GT数学报告SHA。单位检查h_i与精确gap差分、椭球边界精确旋转的余项覆盖及q=0。实际评价只读5条development profiles，输出每点误差/score/单位q支持系数、全局q_dev、按scene/origin/τ的预算和原始计时。独立cal/test、controller及plant不运行，H0/landing_success=null。
