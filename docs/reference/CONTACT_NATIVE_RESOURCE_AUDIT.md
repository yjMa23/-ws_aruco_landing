# 原生资源复用前的有限成本审计

2026-10-24，90a6fe4后、实现前。固定JSON/CPJ十二owner和旧670/冷/批量/K6等均STOP，不重跑、调profile/槽/精度/预算。本次只做原193当前P上的有限原语测量，不构造或重放source/plant，不改变任何物理约束或模型。

## 问题与范围

原native solve每次创建dim/QP/sol/arg/workspace并打包A/b；尚不能据此认定分配是瓶颈。上一实际193记录cap的124次native中，最迟roll分区25次prepare总0.541439ms、solve16.725158ms、certify2.656304ms、total19.922901ms；该范围不含未输出cap事件的系数/当前支持，其它阶段也未被据此归因。先判定仅优化准备是否有足够预算价值，避免增加不能解决整体时限的状态缓存。

唯一输入为原已见193数据02dfd5d7…49921f。取其全部state_screen组成员的并集，程序须核恰好六个模型（六轴各一），并保留这些模型在原132组中的所有132项请求（120个state_screen+12个代表current_control）。每个当前完整稳定box增广P、171样本、RHS版本、频域/噪声/原参考与原方向/常数保持。运行端只获P/q/版本与组身份，不获旧dual/点/固定L/GT。此为静态已见原语回归，档案P可作测试输入，不能冒充原因果源现场生成P；没有未见数据或新资格。

为与原source fallback一致，native Problem由完整P去掉位于initial=physical_rows−156处的2n个稳定±unitbox行，原native变量上下界仍[-1,1]，因此可行域完全相同：{u:A_phys u≤b_phys,|u|≤1}={u:A_full u≤b_full,|u|≤1}。核n为2/7、171样本、起始93样本，行顺序/所有binary64系数/稳定box必须逐字面一致；不得删其它行或改b。raw dual长度是physical行数，非负证书按原位置映回全部原行/box，原signed dual完整保留。坐标为原归一化u，物理时间/单位m/rad/s均不变。

复用未修改的export_native和native solve，原ROBUST/100次/1e−9/零Hessian、cold初始化、status/失败、certify与原箱残差不改。不提前构造/缓存QP，不用旧最优作warm初值；一次132，保留全部原始输入、primal/signed dual/原始失败及prepare/solve/certify/total、初始化/编码/输出/压缩fsync/退出的parent账。

## 精确核验与先冻停止门

先测选择/形状/版本/稳定box/去box还原、无旧最优输入、错序/缺失重复/非有限、失败bound不可消费、成本账与资格边界。再开发/隔离构建原native7 GTest、新Python及全仓791通过，冻结唯一测量。

两个独立读者核全部当前原行和单位盒证书：λ_i=max(0,raw_i)为原native certify语义，U_exact=Σλ_i b_i+Σ_j|q_j−Σλ_i a_ij|，reported bound必须≥该精确值。signed raw不改；负乘子数、被置零质量及完整误差补偿必须报告，不能把粗大残差称紧致成功。另评价端读取原固定point_exact，Fraction/独立整数有理算术分别核其全部原P/box严格可行和同q/c精确L；输出原绝对/相对gap和1e−9紧致性，不能因资源问题放宽物理或窗口门。运行端不含这些点。

成本先决门：全部原始结果/版本/证书通过，prepare总和至少1ms，且prepare/total≥20%，才允许另行冻结状态复用实现。门是“在保持本次solve/certify成本不变的准备消除记账”下的工程优先级规则，不是对未来cache/并发/完整源/WCET的数学上界；不能把重排后未知solve成本算作已证收益。任一未过，停止推广allocation-only假设，不实现无依据缓存，不改阈值/数据/profile重测；保存具体原因和反例。若过，也只能进入原语等价/成本开发，不直接全源：必须明确同n/m/phase版本、QP数据重装、sol/workspace冷复位，原status/iterations/primal/dual/bound逐位同原，所有失败和形状切换保留。

本审计不改变支持界/窗口，不能声称改善原110ms或另160ms数学窗；没有完整未来查询/窗口、源50ms、交接采用或plant接触/驻留。原110−假定50=60<Tc100及不同旧源后0保持。总目标仍须同输入/参考/物理门、真实采用后Tc100且当前UAV可达，原5m/30s/5mm/39或42/NMPC/接触合同下完整观测命令闭环、长失效恢复、五场景/独立未见controller/失配非对齐/公平baseline。H0/source/adoptable/fullgoal=false。仅离线，不push/reset/clean/删证据，不SITL/Gazebo/实机/Land/Disarm。

实际前精确点澄清：原state_screen固定point_exact有409个非dyadic分量，不能强转binary64或假定分母为2的幂。独立整数读者用gcd约分的整数(n,d)直接做一般有理加/乘/比较；native输入binary64仍用as_integer_ratio精确嵌入。原点/原L不变，非dyadic点不是算法失败或放宽严格性理由。首次dyadic-only读者草稿保留，尚无132原语执行。
