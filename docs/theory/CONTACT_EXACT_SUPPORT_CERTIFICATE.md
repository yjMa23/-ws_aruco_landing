# 从数值发现基独立构造精确非负支持证书

2026-10-23，先于本方法代码及实际执行。承接SYSTEM §14.132；旧连续原始流的117/120紧致性FAIL永久STOP，不替换其任何证书/门或重跑其完整实验。原数据全部已见development回归，不重新称未见。这里不是改变旧LP/QR的精度、顺序、seed、噪声、频率、先验、物理行或阈值，而是为全部新非零q统一采用另一种可核证书构造，数值发现只提供行ID。该方法自身仍可能失败或太慢。

## 原问题与合同

P_v={u:A_vu≤b_v,|u_j|≤1}，n=2或7；A/b/q是原binary64表示的精确实数。坐标、m/rad/s单位、版本V=(episode,axis,generation,leaf,samples,rhs_revision,row_count,matrix_sha256)、原因果历史/first/reference以及系数4→RHS→current6+future14依赖沿用原理论。新方法不读取旧oracle λ/点/L或GT。旧固定基精确诊断仅支持开发理由，不能进入运行时证书输入。

数值Session的相邻边发现、100pivot/1e−9门、原QP后端和失败合同保持。每q只携带实际末基n个行ID，重新factor，保留其原始binary64点/乘子和完整数值primal门；只有原NUMERIC_OPTIMUM且完整数值primal通过才尝试新构造。不接受budget/cycle/solver失败的基作成功入口。隐式box行稳定追加于原m行之后，不虚构物理行号。零q用明确零证书，不伪造可行零点。

## 固定精确构造及证明

对实际基B和原q，将每个binary64通过符号/指数/尾数解码为 dyadic 整数×2^e，包含subnormal及−0；不经十进制往返，不设更高浮点精度，不调容差。构造Bᵀλ=q。每个方程乘该行全部dyadic项（含q）的最大2幂分母，得到完全等价整数增广系统Mλ=c。

以既有系统Boost multiprecision cpp_int/cpp_rational作固定整数Bareiss消元：每列取当前最先非零行，必要时交换；对i,j>k作(M_kk M_ij−M_ik M_kj)/previous_pivot，除法必须整除。奇异、非整除、输入非有限或分配失败即记录拒绝，不搜索另一组基、不改精度。previous初值1；只交换当前active完整增广行（含RHS），previous保持上一已用pivot的带符号值，不因本次swap额外变号或取abs。每步保存旧pivot/M_ik，更新全部j>k至RHS后才置M_ik=0，并令previous=旧pivot；末对角0拒绝。三角回代产生每项精确有理λ；再逐方程以整数清分母核Bᵀλ=q。每项λ必须精确≥0；真正负值即使很小也拒绝。

仅此后按固定整数商下舍把精确λ转为新的finite非负binary64权重w：对λ=N/D>0取e=floor(log2(N/D))，normal时Q=floor(N·2^(52−e)/D)，按指数e与53位Q直接组装binary64；subnormal时Q=floor(N·2^1074/D)直接组装尾数。负移幂移至分母；e用整数bit长度及一次精确比较确定，不用浮点log。λ>DBL_MAX拒绝；λ=0明确输出+0。须再次核exact(w)≤λ且λ<exact(nextup(w))，最大有限数只允许λ=exact(w)。不调用可配置精度、不靠十进制或不明确的convert舍入规则。记录完整分子/分母及新w，不覆盖原数值raw λ。正exact值下溢为0时显式记录，仍以残差补偿；exact0转0不是截断负值。以原Interval运算和完整原行/box计算U=b_Bᵀw+||q−Bᵀw||₁，数值转换/残差/向外舍入全部包含。任意u∈P，w≥0给qᵀu≤b_Bᵀw+|q−Bᵀw|ᵀ|u|≤U，因此不依赖数值primal的精确可行性；原numeric全行门仍是发现质量门。精确可行L只由独立评价读者建立，不在线扫描全A有理数或把本次数值点当L。

该全新证书的来源标EXACT_BASIS_CONSTRUCTION，独立schema同时保留发现raw、基行ID、exact λ、转换w、U及所有实际耗时。旧读者把weights与raw_lambda绑定的规则不修改；新读者独立重核实际B/q、精确等式/符号、转换关系、完整P版本、向外残差和原tightness。不能只证明exact0后直接将旧负λ改0，也不取旧bound/min。

构造失败只允许原固定完整HPIPM一次回退，若Session内部已调用backend则用其实际raw，不再第二次。其raw所有乘子finite且≥0、原solver门/完整数值primal门通过后才按原Interval构造自身U；无证即失败，保留完整失败。不加入新scaling/solver、basis搜索或精度阶梯。

## 范围与成本

首次实现仅支持证书内核和固定静态筛选，phase直接复用已实现的严格因果点见证，不扩源。完整源还须解决所有初始化/更新/重捕获/必要证明输出、均值封口、连续包络及发布/交接/采用时钟，不能以精确算术核通过50ms。Bareiss与精确乘子编码全部计时，系统Boost1.74是显式既有header依赖，无新安装。

193必要6588支持在450ms下即使其余全免费也仅68.306µs/项；cold1008752支持仅51.417µs/项，不能从7维小矩阵推断足够快。完整case parse/model构造、所有发现/精确构造/回退/证明/编码/flush/父close/fsync/子退出和所有失败都要计入；原source193288.105586ms和冷1002073.589489ms不抹除。

## 固定验收顺序与停止

1. 理论/BUILD/独立设计读者先冻结；单元验证binary64含subnormal/−0/nonfinite、exact0/真微负/奇异/坏行/整除、dyadic等式及输出向外证书；异常/因果版本/唯一fallback/timeout均不可采用。执行前冻结工具/ELF/输入及新独立读者，不读取旧producer输出作证书。
2. 一次原193六模型0/1/78/96/107/268×20共120方向，只改变统一新证书构造。全部原raw保留；独立fullP/q/版本、exact等式/非负/转换/残差及gap≤1e−7 max(1,|L|)全过；同一冻结120下界可再次重核，不把seen改unseen。任何失败STOP本方法，不切换求解精度/行序/seed/阈值或给三失败特例。
3. 120通过后才一次固定2182组/1088phase/15340支持电池。此前必须完成独立逐binary64历史RHS/append/box/cap/product重放身份资格，不能仅依prepared SHA或稀疏pool；所有phase有严格Fraction非空/排空证，直接LS≥90%；所有支持有原tightness。任一失败不继续成本。
4. 数学全过才固定三对control/joint，顺序control/joint、joint/control、control/joint。两臂同完整物理输入和新必要证书schema，control用原Session/完整phase发现，joint用连续原始发现/严格QR点；每对完整outer joint≤80%control，cold100和193各必要数学业务≤450ms。保留初始化及全部失败，不能减轮询/codec/实际输出成本；任何失败STOP，不改encoding或重采样翻案。
5. 只有上项全过才核同参考200cell窗口≥160ms/假定50ms后≥110ms；旧真实延迟后窗口仍0，不将其填零。随后另冻实际251完整源回归及源每帧50ms/真实发布交接采用/当前可达门；再另冻新源独立资格/未见controller/五场景原plant完整观测接触驻留恢复和公平矩阵。

H_s=0、source/可采用命令/接触/完整goal=false，直至各全范围验收。仅离线；不启动SITL/Gazebo、不在线接管或发送实机命令，不Land/Disarm。算法候选失败不是物理不可行证明。
