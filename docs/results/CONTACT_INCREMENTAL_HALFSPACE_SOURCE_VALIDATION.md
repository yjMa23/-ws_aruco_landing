# 固定坐标增量半空间源基础验证

2026-10-19。新增Session.append只在同参数坐标追加新面，保留旧行/初始box索引和有效缓存；先在副本验证分配再swap。原100替换/1e-9/一次固定HPIPM及全部旧约束保持。未调用append时，原40矩阵16080查询/16120全部非时间记录与冻结混合版本一致。

原development 3005帧经已有coasting/图/噪声转换后，以首可见帧+15s的固定参考追加六通道观测；15s来自冻结30s预算，不读未来。20前缀全部六通道输入逐值同原；包含两条首帧缺失轨迹和10次yaw重捕获，只重建yaw历史。27384个实际新增面由80位区间逐项核验，2160个正负支持由Fraction核稳定行号残差及31个完整后端dual，全部通过、31后端全status0，最大额外rhs1.188802e-12。29项C++（7新增/原22）及4项独立Python通过，无GT/cal/test/控制或plant调用。

原source_append 3005样本mean/P95/P99/max=15.344026/28.046/30.698120/44.343μs。2160支持含回退mean/P95/P99/max=70.021786/170.103600/958.849780/2184.95μs。原20个含108支持的完整parse/append/query/serialize/flush帧mean8.719684/max18.270870ms，20/20无50ms miss；全部3005帧及原16080回归的原/冷嵌套原始时钟保留，查询帧单独统计，不能用3005帧P95隐藏稀疏重查询帧。统计/计时边界见complete_timing_ledger.json与实际wrapper/job退出收据，不含图像/上游、完整自适应森林、名义/连续几何、窗口、NMPC、采用或plant。

该实现是完整频率根叶的增量基础。根叶z区间最小宽度仍146.726584mm，最大601.581047m，紧致性/可用窗口开发门未通过，H0。它不替换已验局部系数细分结果，也不证明物理不可能；下一步必须迁移完整频率分割/局部系数收紧并接原生连续包络/状态相关gap。旧41.575mm球失败、原402-query批7/40超50ms与全部历史FAIL保持。

354 base成员31004676B和现有HPIPM/BLASFEO完整消费依赖已实际写出/fsync/重读。冷源码新构建29 C++/4 Python、原16080、3005流及全数学核验均exit0；全部8170非时间stream记录、输入和数学报告同一。冷源码与vendor由字面包恢复，未依赖原acados prefix。全部进程自然终态，metadata/最终收据恢复见[索引](CONTACT_INCREMENTAL_HALFSPACE_SOURCE_EVIDENCE_INDEX.json)和[重放](../guides/CONTACT_INCREMENTAL_HALFSPACE_SOURCE_REPLAY.md)。

初始输入构造错误假设每条episode首帧可见，实际constant/combined首可见tick1；assert exit1、原生成器/可见性复现保留，修复为按真实首可见帧初始化，未改数据/噪声。一次元数据检查错误使用pass_字段的工具exit1另存诊断，改读父实际independent_exact_checks_pass字段；不作为算法失败或证据通过。

保护6文件/HEAD/空暂存区和diff检查通过，无stage/commit/push。完整观测驱动的一般窗口/owner/NMPC/独立执行接触驻留、未见controller/非对齐/失配、共同公平实验、完整上游时限及全仓最终build/test仍待验收，Goal ACTIVE。
