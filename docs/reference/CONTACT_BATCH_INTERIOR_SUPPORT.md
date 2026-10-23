# 完整约束上的批量原始—对偶支持与可行性证书

2026-10-24，0cf2204之后、实现之前。本文选择一个新的test-only候选；不是旧单纯形、精确基、逆缓存、QR、working-row或K/分段路线的新profile。原完整A/b/单位盒/噪声/频率/先验保持，禁止读GT、控制命令或更改NMPC/plant。尚无实现、性能或源资格。一般内点背景见[Boyd/Vandenberghe课程 §11](https://web.stanford.edu/~boyd/cvxbook/bv_cvxslides.pdf)；下列不等式专用Newton消元和证书在本文明确推导，不能将数值收敛当成数学证明。

## 问题、坐标与数据

P={u∈Rⁿ:A u≤b,−1≤u≤1}，n=2或7，原物理行最多2048；归一化系数无量纲，q与b按原Specification保持。qᵀu的单位由该方向的原米/弧度及导数阶决定，不能跨axis/导数比较。仅接受有限binary64原输入；额外盒行按(+e_j,−e_j)、rhs=1追加，即G,h。所有原行保留，单位盒原已含的重复行亦不删除。

同一个key/坐标/revision/P的J个q一次构造G/h，J≤20；不能将旧P coeff4与收缩后的current6/future14放进同一P。每次同步拥有当前原输入，并重建数值准备；只保留一个可能的旧primal点作为待核猜测，不保留旧λ/基/逆。旧点须在新完整P逐行向外重验，才能成为该版本非空证明；A或RHS变化不自动授权复用。坐标变化或维度变化清点。版本严格递增，期限/异常/批中失败后失效，更高版本才恢复。

观察时间、source发布、交接和命令采用时钟仍遵原合同；本模块只使用steady_clock期限并返回revision，没有source授权。期限包含同步、全部batch、必要认证和结果构造。调用者不得用本体耗时替代真实输出/全链时钟。

## 一次批量内点求解

对每q，解min cᵀx s.t.Gx+s=h，c=−q，s>0，λ>0。内部使用ρ_i=1/max(1,max_j|G_ij|,|h_i|)做数值行缩放；乘法以binary64存储。这只生成数值候选，最终所有门仍使用未经缩放/修改的原G/h，λ_orig=ρ·λ_scaled。原矩阵不改，舍入误差最终由原残差认证；缩放值非有限/零则拒绝。

起点x=0，s_i=max(1,|ρ_i h_i|+1)，λ_i=1；不要求primal起点可行，不把s当真实slack。r_p=Gx+s−h、r_d=Gᵀλ+c、μ=sᵀλ/m。每个Newton步消元：

```
G Δx + Δs = −r_p
Gᵀ Δλ = −r_d
Λ Δs + S Δλ = −r_c
H Δx = −r_d + Gᵀ(r_c/s − (λ/s) r_p)
H = Gᵀ diag(λ/s) G
Δs = −r_p − G Δx
Δλ = (−r_c − λ Δs)/s
```

每迭代每q一次LLT因子，predictor/corrector两rhs复用该次因子；不跨q或revision复用因子。先r_c=sλ求affine步，计算各自保持正值的最大primal/dual步α_p/α_d，μ_aff和σ=min(1,(μ_aff/μ)^3)；corrector用r_c=sλ+Δs_aff Δλ_aff−σμ。最终分别用0.995·min(1,min_{Δv<0}−v/Δv)更新primal/slack和dual。所有中间值须有限且s、λ严格正；无clip、fallback、重启、jitter或事后调容差。LLT失败/60次耗尽/过期即失败，保留具体原因。

batch按相同G/h准备共享内存，外层共同迭代；各q的H/状态仍不同，不谎称共用一个H。先实现确定性单线程内核；不从理论操作数承诺50ms。每步O(Jmn²+Jn³)，存储O(mJ+Jn²+mn)。没有免费的旧oracle和预置最优点。

## 原模型证书与停止

仅用本次非负、有限、未经截断的λ_orig。以已有Interval向外计算B=Σλ_i h_i，C_j=Σλ_i G_ij，U=B+Σ|q_j−C_j|。对原单位盒内任意u，有qᵀu≤B+(q−Gᵀλ)ᵀu≤U。稠密小正权重不能被阈值删掉，若必要压缩须另有精确展开合同，本候选不实施。

primal必须通过原完整numeric门max_violation≤1e−9且全部原行/盒的Interval严格可行检查。以原q和本次严格点向外算L，运行时停止需U_hi−L_lo≤1e−9·max(1,|L_lo|)。该内部gap不取代真实开发独立的固定L：独立读者仍按原1e−7·max(1,|L_exact|)门逐实际q核，不读取producer近似点冒充冻结评价银行；没有L即pending/fail。

数值残差/互补仅用于决定何时尝试完整认证（两相对残差≤1e−10、mμ≤1e−9）；认证未过可在同一60步内继续，不换profile或隐藏重试。严格非负和原向外U有效但不紧仍失败。

## 联合可行性与因果收缩

require_phase的batch先尝试当前完整P上的零点/保留猜测；否则一次运行本请求真实的coeff等支持。任何已独立向外核完整P严格可行的本次primal即可证明NONEMPTY，因而不要求再解一次独立phase最优值。它不授权绕过原phase的空/未知门，也不删除节点。用于base的coeff在同一原P上求，只有NONEMPTY后才消费cap，物理因果顺序保持。

若仍无严格点（含无q的refined请求），只运行一次同内点核的phase：min δ，A u−δ≤b，单位盒u不松弛，δ无盒界。phase原始δ目标c=(0,…,0,1)。有严格原P点则NONEMPTY；否则用原phase λ的B/C及物理权重和S_I>0，D=(−B−Σ|C|)/S_I，全部Interval外界。D_lo>1e−10才EMPTY，其余UNKNOWN。不能对无盒的δ用支持残差盒公式。空/未知/任何要求的支持失败都不得形成有效batch。完全非Slater/boundary也可能UNKNOWN，保留为算法失败，不推物理不可行。

因此新方法同时覆盖：省去已由严格点证明的独立phase求解；所有coeff/current/future走同一新批核；原G只准备一次；每个结果只存原λ/point/Interval，不生成旧库映射/整个simplex basis或重复A。独立评价仍取得全部必要数据，实际编码/输出全计时。以上是待验证成本机制，不是已获得节省。完整源需另外真正重建树/cap/RHS/长失效重捕获，不能用静态历史P冒充。

## 有限验收与停止门

1. 先合成：analytic n2/n7、有界/空/非Slater、同P多q/零q/相反q、行缩放、错版/乱序、stale/nonfinite、预算/期限、同步失败/恢复；独立Fraction重核原全P/λ非负/Interval外界/phase。开发及复制源隔离构建测试全过才允许真实数据。
2. 仅一次原六模型0/1/78/96/107/268与120个既定q的已见筛选，原完整P及原固定L/参考/时间不变。全部支持有效且原tightness门通过；包含准备/所有查询/认证/必要编码/实际输出open/close/fsync/exit的outer≤25ms，作为进入下一开发步骤的必要筛选，不能当公平80%比较或完整source50ms。失败保存反例并停止本profile，不调步数/缩放/σ/精度/次序，不扩评价寻点翻案。
3. 筛选过门后才冻结完整2182/1088/15340有限合同；原fullnumeric/phase/紧致性及cold/193各≤450ms开发门不变。再冻结公平比较、原200连续cell及实际延迟后的窗口：同输入/参考/5mm/时钟/物理门，完整必要窗须保持或改善原160ms，并在真实采用时刻保留Tc100ms；旧193实际延迟后0不能称可用。
4. 最终新源init/update/长失效reacq/所有支持/连续包络/必要编码/实际输出每样本≤50ms，完整控制链另报；任一超时/stale/无效均无可采用命令。所有慢帧/初始化保留，独立未见资格另冻，已见只作回归。

任何算法失败不证明原任务物理不可行。原初态/30s/5mm/Tc/39或42/NMPC求解门和已有接触合同不改；完整观测命令plant接触、反弹、连续驻留恢复、未见controller/失配/五场景公平仍未完成。
