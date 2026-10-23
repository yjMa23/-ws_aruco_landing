# 完整物理集合的持久对偶 LP 事务

2026-10-23，承接c4193f1。固定等价行、旧精确/QR/working-row/逆缓存及Bernstein路线保持STOP；此文只定义一个新的待验证候选，不回填其任何结果。原HPIPM的H已经为0，原问题本来就是LP；不能称为把正则QP改成LP的数学化简。原Session也因子化n阶矩阵，转置表示本身不能证明加速。区别是直接用成熟原生simplex维护完整LP事务，替代旧缓存→自定义pivot→HPIPM回退→每q精确构造链。

## 输入、坐标和版本

沿用原原因果模型P_v={u:A_v u≤b_v,|u_j|≤1}，n=2或7。u是原归一化系数，不是真实UAV状态；输出位置m、姿态rad、导数/s和相对NED约定不变。A/b/q均视为原binary64的精确实数。完整key=(episode,axis,generation,leaf)、reference、samples、RHS版本、原三时钟、matrix/literal SHA和所有原行保留。输入仅来自实际观测产生的当前P及当前q；不读取GT、旧oracle点/乘子/下界、冻结失败输出或未来观测。

同一key并不保证A相同。原2182组只读逐bit审计得到544新key、563次完全同A、550次原A前缀追加、525次A改变；base→refined只有19次同A、525次A改变。不同维度/非前缀/任何A位变化必须销毁运行时LP状态并按当前完整P重建；这是运行时内存生命周期，不删除任何证据。只对当前完整版本执行真实q，不能跨RHS、generation或reference消费旧证书。

## 支持问题及证书

令Ã由原A后接按列正/负单位行，b̃由原b后接2n个1。对每个非零q求

```
min_w b̃^T w,   Ã^T w=q,   w>=0.
```

这是原max_{u∈P}q^T u的对偶，不删除或放松原约束。LP只有n条等式、m+2n个非负原变量。对P非空且有界时强对偶给相同最优值；P空或数值失败不产生可用预测。所有w默认下界显式核为0、上界为库的无界语义，不给u或phase增添非负限制。每q真实solve，仅复用库内部发现状态，不将旧w当新q的证书。

原生API读取的完整w必须有限且逐项>=0；任何真负/微负均拒绝，绝不截断。仅跳过精确为0的项，按当前原行ID升序及原Interval运算重新计算C=Σ_i I(w_i)I(Ã_i)、B=Σ_i I(w_i)I(b̃_i)，U=B+Σ_j I(magnitude(I(q_j)-C_j))。这覆盖原binary64、数值等式残差及全部向外舍入：任意u∈P有q^T u≤b̃^T w+||q−Ã^T w||_1≤U.hi。API的objective值、旧bound/min、缩放后的内部数值或solver status均不替代U。

对偶LP的等式row dual候选应为原u；必须通过正/负解析例及缩放例确认库返回的是原坐标与符号。每非零q仍按原stored-A逐行逐列顺序核完整numeric violation<=1e−9及unitbox；不得从此数值点推严格非空或独立紧致性。q全0明确输出零上界/零w，不伪造非空点；原P的非空资格是另一义务。没有私有Session、HPIPM、QR、NNLS或exact后备；任何失败保留raw并令该查询无资格。

## 原phase的转置问题

原phase为min δ，A u−δ≤b，只有u有硬unitbox、δ无界。另维护n+1等式的LP：物理列为[A_i;1]，box列为[±e_j;0]，右端r=[0,...,0,1]，目标仍min b̃^T w，w>=0。其对偶为max t，A u+t≤b及unitbox，因此t=−δ。不能给δ设置单位盒或将box列计入S=Σ_{原物理行}w_i。

成功status及有限row dual只给候选u,t。若I(u_j)包含于[-1,1]且按原列序的每个I(A_i)·I(u)上端<=b_i，则该实际binary64点严格证明原P非空；phase的数值δ不替代这项全行检查。否则仅在完整w有限非负时，从I(0)按physical原行ID顺序以I(w_i)向外累加S_I；S_I.lo>0才构造D=(−Σ_i I(b̃_i)I(w_i)−Σ_j I(magnitude(Σ_i I(Ã_ij)I(w_i))))/S_I。不能先用double求和再把rounded_sum包成点Interval替代S_I。对任意原phase可行点，非负加权原不等式加单位盒残差给δ>=D.lo；只有D.lo>原1e−10才证明空。其余为UNKNOWN，无可用预测。数值S不假装精确1；无需其等式恰好成立。独立读者以Fraction核点/原行/权重/残差、除法和版本。

## 持久事务及失败

每key分别按需持有support(n等式)与phase(n+1等式)原生LP；库拥有状态，不自行保存逆或跨q乘子。完整同A的真实b变化，在对偶中是目标系数更新；旧w仍满足旧q的等式，可作为发现起点。原物理行追加对应新的非负变量列，旧w补0仍可行；原box列保留稳定映射。物理逻辑行ID仍是当前原A顺序，不能把追加后的库列号直接当原行号。同P改变q是等式RHS变化，原u仍对原primal可行，但旧w未必满足新q，必须真正重优化。库是否少pivot仍是待测事实。

每个库列固定标识为(physical,原行ID)或(box,j,sign)；append把新physical列放在库列末端、已有box之后。输出重排为当前原A顺序后接固定box顺序，phase的S只遍历physical标识，不按库列前m项推断。逐版本核映射一一覆盖、无重复遗漏，原b目标更新也经同一映射；任何映射/shape失败不可用。

更新须先完整验证形状/有限性/版本/位身份，逐API检查返回值；任何部分更新/回调异常/分配失败将该运行时状态标无效，不能继续输出成功。重新捕获必须从当时真实历史重建并计全部成本。真实因果顺序仍为冷base/refined phase→旧P四coeff支持→原cap/product及逐行nextafter RHS收缩→当前P的current6/future14。原同参考均值依赖完整current union，不换中心。静态冻结电池不自动成为原因果源：其输入历史RHS虽已资格，完整源仍须重算该依赖并核相同版本。

## 固定原生接口资格

只用已装lp-solve5.5.2.5-2build2的公开C API和匹配官方头，不猜结构布局。presolve明确关闭，以便原行/列/row dual可核；其余simplex、scaling、数值默认值通过公开getter在真实数据前记录并冻结，不根据结果选择profile。所有API返回及实际version/库/头SHA核对；不得静默退到别库。原成功门为OPTIMAL、有限数据、实际每次solve总迭代<=100，再加以上独立证书/原numeric门；任何abort/超时/非成功均失败。set_maxpivot只是重分解间隔，不能冒充总迭代上限。用put_abortfunc/get_total_iter核实际预算，最终迭代>100即拒绝；计数重置/回调频率/原row dual映射必须先用纯合成资格，未核前不执行真实方向。

## 量化验收与停止

1. 本理论/BUILD及独立数学审查先完成；先仅取得匹配头闭包、ABI、解析LP、重复solve/真实b更新/追加/重建/phase、严格负w与非有限拒绝、100迭代和超时回调的纯合成资格。冻结实际源码/ELF/公开getter profile及独立读者后，才允许一次真实开发执行。
2. 一次原193模型0/1/78/96/107/268的原120新方向。完整P/原q/版本/时钟及raw保留，独立全部非负残差证书和原gap<=1e−7 max(1,|L|)通过；任一失败STOP本固定候选，不换solver/profile/次序/精度或加特殊证书翻案。
3. 120全过才一次原2182组/1088 phase/15340方向电池。全部phase须严格非空或严格空证、无UNKNOWN，全部方向满足原紧致性；原LS263/980仅保留旧方法失败比较，本新primaryLP不声称通过旧LS捷径门。所有真实库构造/重建/更新/phase/支持/证书业务cold100与193各<=450ms；任何数学、身份或成本失败STOP，不接成本配对/窗/源/caltest。
4. 完整电池全过后，才另冻同原输入/相同完整输出范围的原实现control与新事务joint三对cost执行协议，不能用逐q重建的人工慢control或历史非配对值制造80%通过。原三对joint完整outer<=80%control门保留；该协议必须在配对运行前独立审定，不由跑过的时间选baseline。
5. 以上全过才核同参考/时钟/物理门的完整200cell窗口>=160ms及假定50ms后>=110ms；旧实际source193288.105586ms后剩0保持。完整新源必须包含初始化/更新/长失效重捕获/全部支持/连续包络/必要编码和实际输出，每帧<=50ms，另报告完整控制链时钟；超时/陈旧/无效绝不产生可采用命令。

原cold100为8752支持+1088phase=9840项phase/query义务，193为6588；其中零方向用明确零证书，仍计身份/验证/输出，不伪称实际solve或从总账删掉。即其他成本全免费，50ms也仅给每项5.0813/7.5896µs，450ms仅45.7317/68.3060µs；新版本必要repair只会增加。原backend全免费仍有169ms级其他链路成本，故不能从新kernel通过外推完整50ms。全部慢帧、失败、初始化、模型/hash/解析/必要编码/flush、父wait/close/fsync/exit均保留，不能用小basis/复用次数代替wall上界。

原完整电池的非support数学业务为cold131.019690ms、19379.131896ms，也各超完整50ms；若这部分原样保留，450ms中只剩318.980310/370.868104ms给原9840/6588次任务，即32.4167/56.2945µs/项。这是原测量的条件性反事实，不是新运行预测。本候选没有减少非零q的真实LP义务；pricing、原full-A numeric门、w读取及fresh残差仍按原完整模型计时。完整源的必要编码/输出及该非support成本若未另实际解决，则即全部LP免费也无完整50ms资格，不进入正式controller实验。

完整观测→四态/owner/Terminal NMPC→实际命令/原plant接触、反弹、Tc驻留和恢复仍另逐项验收；原初态/30s/5mm/Tc100ms/39或42/NMPC求解门、未见controller/失配非对齐/五场景公平不变。全部已见数据仅回归。当前H_s=0、source/adoptable/fullgoal=false；仅离线，不启动SITL/Gazebo、在线接管、实机命令或Land/Disarm。候选失败不是物理不可行证明。
