# 因果支持提案与当前P严格均值见证

2026-10-24，644f14e之后、代码之前。初始化phase点在193仅4/275仍可用。本模块读取原因果查询槽在系数支持时已实际计算并按当前全P数值检查的顶点提案，检验固定均值能否低成本给出当前P严格点；不重启已STOP LPsolve/IPM/profile/K6，不改求解调用、预算、物理P、数据或控制状态。

原u为无量纲预测系数，非UAV实际状态；原noise/frequency/prior/cap/product/RHS、原约5m/30s/5mm/Tc100/39或42/NMPC门与GT边界保持。Support新增只读numeric_point(slot)接口：仅当缓存valid、finite且checked等于当前增广行数时返回点副本；append/RHS后未复验返回空。返回只是原numeric1e−9候选，不证明严格可行、最优或原backend合格。不得用该接口将原失败改标成功。

Axis可选ProposalSink默认空，默认算法/序列化/求解顺序不变。callback只读取当前全P/参数坐标/样本/RHS版本、当前四个coeff方向的原结果与点，或current预测后的当前P上下文（affine同时带d0正负点）；引用只在同步callback内有效。仅诊断程序启用，保留完整原默认记录，提案另流输出。初100与193采集，之前/之后所有初始化/慢样本仍实际执行并保留。故该次194源执行是新增提案接口的必要开发/回归，不是重跑旧STOP算法翻案。

固定均值：harmonic按原−e2,+e2,−e3,+e3四点，affine按current−d0,+d0两点。原每个请求必须原门接受、点有限n维且在其实际source P全行/单位盒满足原numeric≤1e−9。n2/7、相同key与spec除amplitude的全部坐标身份；harmonic source为本次coeff precontract P，target是随后cap/RHS收紧后的完整current P。不得把source点的numeric资格当target资格。

m_j依原点顺序执行binary64 m_j=Σ(x_ij/N)，每项先除N再逐项相加，不重排、调权、增池、投影、MIX或另求phase。m只是未信任系数提案；即使各点只numeric可行，只要独立当前全P的Interval逐行证明Am≤b及|m|≤1就能提供严格非空点。发布完整m、最大向外残差及行号，任何正上端/非有限/缺点/错版/原查询失败均拒绝，不裁残差或缩球。独立Fraction从实际原点重算相同binary64均值和每行精确残差，再用整数有理点检查器核对；不调用LP或使用GT。

必要门：新hook开发/隔离单元异常通过、旧全部GTest与旧默认194非计算时间字段逐字节回归；实际新194输入必须同原SHA。193完整275 key/P/q/reference/clock覆盖且与原模型逐值一致，所有采用mean的原门/numeric/Interval与独立严格点证明通过；至少248/275（90%）mean严格合格，193全275均值构造/数值核/全行Interval证明合计≤10ms。缺点/拒绝全量计入分母与耗时，不过滤慢帧。frame100另完整报告但不作选择门。门失败STOP该固定均值规则，不调权/顺序/新点组合或扩完整5500/源/caltest；不证明物理不可行。通过也只授权下一个真正联合发现/完整因果时限协议，不使旧后端成本失败翻案。

完整parent source从启动/依赖、原194观测、初始化/更新/全部旧支持/包络/编码实际stdout/提案文件flush/close/fsync/exit均报告，逐frame源through-flush保留（注明另流最终fsync范围），所有超50ms仍FAIL，10ms子门不称完整源50ms。默认输出回归使用原7c5186…b971完整capture，物理时间/H不屏蔽，仅原定义计算时间字段忽略；不同probe/原source/journal计时不互换。无窗口/控制器/NMPC/plant新资格；完整5500/同参考200cell/实际发布交接采用后Tc100与当前可达及五场景等完整目标保持未完成，仅离线。

均值核编码前补充：完整行Interval求和跳过精确零项，系数±1直接用精确符号变换，首项直接赋值；若结果区间退化且等于原b，则残差精确为0。仅用实数恒等式去掉无意义向外扩张，不clip正残差/改原行；其余加乘减仍原Interval向外运算。该规则在看到任何真实提案前冻结，特别保留单位盒贴边等式的可证性。
