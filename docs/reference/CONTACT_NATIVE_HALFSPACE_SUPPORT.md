# 原生有限半空间支持与相位排除证书

2026-10-19，编码前。独立于当前局部系数模型的数学核验；只复用既有pinned HPIPM/BLASFEO和已验证Interval，不修改任何生产者/原模型/噪声/球/任务门或全频率类，不读GT或cal/test。目的为测量原生LP成本和认证机制，不能以这个小算子通过宣称全源50ms。

## I/O、域和边界

输入n∈[1,7]、m∈[0,2048]，binary64有限A∈R^(m×n)、b，unitbox u∈[-1,1]^n。support还需有限q∈R^n；phase要求m≥1且不接q。A为row-major，所有长度/有限/资源检查先完成，非法抛invalid_argument，不进入后端或控制。输出raw status/iterations/完整primal/上侧行dual/LP准备与求解+认证成本；只有status0、全部输出有限且证书可构造才valid；失败保留raw，不解释为可行/空或给控制许可。

HPIPM沿既有acados v0.4.0依赖，H精确零：support min −qᵀu，A u≤b与unitbox；phase min δ，A u−δ≤b、u∈unitbox，δ无额外box。用lg_mask=0去掉下侧而非人工大负数，不加软约束、QP成本或新物理边界。固定ROBUST默认，max100 iter、四项tol1e−9，cold start，不做备选参数/solver搜索。内部数值正则沿pinned后端默认，仅后端迭代实现，不把其primal当数学边界。

## 独立于primal的证书

从有限raw行dual取λ_i=max(0,raw_i)，其任意非负值对原A/b均有效。支持上界为 U=bᵀλ+Σ_j |q_j−(Aᵀλ)_j|。对任意原集合点有qᵀu=λᵀAu+(q−Aᵀλ)ᵀu≤U，不要求精确对偶站立性、primal可行或已达最优；可能宽但不能向内。phase令s=Σλ>0，则 L=(−bᵀλ−Σ_j|(Aᵀλ)_j|)/s是minδ的下界，仅当向外存储L>原1e−10才允许严格排除。0/负或分母不能认证正则不排除，不能用raw positive fun剪枝。

所有积/加/除用现有向外Interval逐步nextafter，support取hi、phase取lo；不依赖近似站立性误差阈值。假设与已验算子相同：GCC11/IEEE binary64最近舍入、渐进下溢，禁fast-math及FMA收缩，证书非有限则明确失效。单元另用Fraction独立核每条存储A/b/λ/q的精确不等式；这不是任意编译器/平台全程序形式化。

## 固定验证和计时

先测试unitbox、截断单纯形、薄/退化可行类、严格空的phase、无约束/零方向、负dual的认证、NaN/Inf/尺寸/资源/分母异常；构造物理可行顶点核支持，不按primal认证。再冻结实现和唯一后端profile。固定已完整交付的40个原z极值身份矩阵，各做三原提前量±支持和一次phase，共280次，输入来自父原模型/已交付诊断，全部留存raw；不使用当前尚未全数学通过的新模型输出。独立Fraction重核所有有效证书，保留非零后端/负结果，无限常数搜索禁止。

记录每调用prepare/solve/certify/total及全导出原样本、mean/P95/P99/max/50ms miss，并与父HiGHS同矩阵的认证界比较但不要求最优相同；native耗时不含像素、估计/全频率/当前模型构建、窗口/NMPC/命令采用/plant。保持冻结5mm/Tc/50ms/30s/39/42。若单原生LP或预算乘数显示直接移植仍超时，保留结果并选择结构性复用，不把局部快当全链通过。完成独立/相关回归、恢复源编译/重放及实际字面恢复再交付本算子；完整Goal继续ACTIVE/H0。
