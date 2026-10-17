# 相同滤波位置历史的截距一致性对照

2026-10-16，实现前合同。父索引CONTACT_COHERENT_TRANSLATION_FIT SHA e327a49c7fd939ddd07fe55f0c8a63c7b7d0e57f0e4f53897235abdfed405c1f。完整离线目标、原失败输入/actual previous/history、原39/42/50ms/统计球及全部运行禁令保持。只用同五controller-development源，不用旧/新cal/test样本选择候选。

## I/O与假设

原stream/config2继续逐帧实际重建原KF/接纳/预测。所有输入、时钟、epoch/episode/seed、拒绝与重初始化、1.5s窗口/至少6样本不变。new helper仅接纳status0/1/2且available、age0的当前base.coarse[0].p；Source沿原proof深复制/认证。原Stream用global position测量与零UAV速度，故该p等于原KF平移状态；原initialize将初始pose加入私有拟合队列，之后每次原接纳更新也加入KF位置。本实验建立同一时刻/值/窗口历史，并逐次核其v/a系数与原当前输出一致（数值比较预算2e−12，仅重放等价检查，不是安全门容差）。

输出独立候选均值DTO，绝不携带旧球/derived proof/H1；新模型恒H0/NOT_CALIBRATED。原base Frame本身不改；不触发控制或plant，不修改production或旧raw-fit失败代码。只改变平移位置，所有原21点v/a/q/w/alpha严格逐字段复制。原CSV中的legacy_*仅原base诊断，不代表候选资格。

## 单因素公式与因果性

对已接纳已滤波位置z_i，在最新接纳时刻t_a建立D_i=[1,t_i−t_a,(t_i−t_a)^2/2]，同原列主元QR求C。C行依次是p_fit,v_fit,a_fit。少于6样本或秩不足/非有限无新shift；initialize/reinitialize清历史与shift。拒绝和缺测不加样本，不清除已接纳拟合；原base预测失效时无候选点，不外延H。

仅在接纳且fit有效时保存Δp=C_0−p_KF(t_a)。对当前时刻及未来原21个点：p_candidate(now,τ)=p_base(now,τ)+Δp；v/a/q/w/alpha_candidate=原base逐位值。缺测期间保持同一Δp，不读未来样本或用当前外推值填拟合历史。因此只改变同一CA多项式的截距，不混入raw测量去滤波或重新计算导数的影响。原离散传播的浮点表示保持，新的相加舍入由独立重放核验，不据预算隐藏负物理余量。

helper输入为纯时刻/NED滤波位置，以最后样本为中心，输出可选3×3系数；非法、晚于中心、非递增/非有限、样本不足和秩不足拒绝，无外部状态副作用。任务时钟中的未来/跳tick由wrapper原base时钟门校验，helper不单独证明任务因果性。wrapper首先调用原stream，原身份/clock失败前不更新本历史。其输出不构成统计界、真实安全概率或执行资格。

## 事前验收

先数学常加速度/不规则采样/非法与秩不足反例，再两新空目录各从同3005帧完整实际计算。base全帧均值与原封存float完全同一；所有候选v/a/q/w/alpha/原支持和invalid集合逐字段保持；每次新fit的v/a与base在2e−12重放预算内，失败必须保留，不能继续称单因素对照。

输出完整candidate31列CSV及3005行系数/shift/历史/阶段与含输出wall成本。baseline直接使用已认证原CSV，不再次制造副本。封存并实际恢复后，独立NumPy只从原base current KF位置/原状态和时刻重建队列/QR/shift，核57545行候选及全部未变列，误差预算3e−12。GT只在独立development四通道误差评价中使用；保存所有逐点误差与五运动×21时域mean/RMSE/P95/P99/max、失效和全部成本。

选择门与前轮完全相同：全五源原supported集合在τ=.05与τ=1s的位置max均不得高于原base，且至少一项严格改善。两次构建完整误差必须相同。门不满足则DEVELOPMENT_CANDIDATE_REJECTED/exit1，旧raw-fit拒绝和所有FAIL保持，不进入新cal/test或控制。门满足也只允许冻结该开发候选及其新前瞻cal/test协议，不复用旧球/旧proof，不表示全链路或着陆成功。完整观测owner/NMPC、非对齐/像素上游、未见controller、执行/观测误差与失配及公平contact仍须另验，GOAL ACTIVE。
