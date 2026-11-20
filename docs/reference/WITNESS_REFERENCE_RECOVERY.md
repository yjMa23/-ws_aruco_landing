# 按需刷新近边界可行参考点

2026-11-08：359恢复与390一次POINT q-ray v2已整合并经fresh检查/actual审查冻结；原第8次390严格POINT gap失败完整保留。修复版0—390（391观测）Source已由producer、完整独立reader及worker/supervisor自然0封口，root也已实际观察工具session61868自然EXIT0并封存observer。reader实际10122.189秒，独立核验391观测、216发布、59400完整当前P、237600端点证书及43200连续cell；receipt SHA `86871ad62f9a9a1b1167b58608d9f6b0c5df2893dafd85679d7da085ebcf9f61`，observer SHA `aecbe148e7d519f51b5a8f8ad87b05c7e5fc857a6f863eee611f3f01152f9b49`。这只授新Source前缀的数学结论，不替代完整任务或50ms资格。新preflight及assembly已实际通过，唯一Full9已在原账本登记第9次并真实运行（root工具session96539）。截至2026-11-08 17:25:25 UTC的只读快照，接近已实际ADOPT/commit至tick305/模型15.25秒，Source记录到tick307；ENTRY、PLAN及终端ADOPT均0。完整功能仍在运行且未经最终独立验收，strict及本次视频尚未执行。事实与SHA索引见[SYSTEM](SYSTEM_OVERVIEW.md)。

## 一次严格POINT q-ray候选（v2已整合并审查冻结，391前缀数学已验证）

390的新阻塞与359不同：同P已有严格POINT，但其目标仍不足原全局门；原phase触发没有可恢复raw的目标收益，不应为此重复LP。只在当前最终见证为POINT、当前原query上界与已认证L仍超原门时，最多生成一次候选，不为MIX的精确组合虚构binary64基点。

令当前原严格binary64点为p，方向为原有限q。遍历完整P的每行及认证器另加的全部2n单位盒，向外计算余量下端S和斜率上端G。G>0时，以单次除法向下的 `down(max(0,S)/G)` 限制非负步长；G≤0不缩步。额外盒使用精确±q分量。初始有限cap为DBL_MAX，正标量商溢出经 `down(+inf)=DBL_MAX` 仍是安全下端，不把它一律判失败。取最终保守步长的一半并向下舍入，仅试算一个binary64候选 `y=p+(step/2)q`；q=0、零步、非法/非有限或无变化时保留原结果，无回溯或额外LP。

步长和浮点y不构成严格下界。候选仍必须依次通过原numeric、完整原P/盒strict_point及原WitnessBank.bound，只有严格认证目标下端更强才替换见证及自有bound_raw拷贝；全局仿射常数、原U和原1e-9门保持。原池21点offer次数、phase状态及原HPIPM ROBUST100iter/四个1e-9均不变，不扩充可接受域。

optional候选行算术或重证中的明确 `unbounded interval` 可保留原有效POINT，但须立即再查原deadline及P/FENV。deadline、舍入环境、非法原输入和其他异常继续传播，原候选/phase/upper路径的错误仍按原规则失败锁存。实际7D反例已证明：可选严格点的目标中间和约1.8e308溢出时原POINT仍有效；v1真实RED、v2真实GREEN及原路径同错仍失败的记录均保留。该回退不允许吞掉原事务失败。

完整规格、构建与输入/输出身份见[原始合同](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_ray_prototype_20261108/CONTRACT.md)、[v2溢出补充](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_ray_prototype_v2_20261108/CONTRACT_ADDENDUM.md)及[最终独立审查](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/point_ray_prototype_v2_20261108/code_review.json)。此前build-only44项公有/旧测试及6项内部补充、实际输出Fraction已完成，2D/7D、390/359/262及近界均覆盖。NewP主线代码现已整合，fresh构建/当前检查现已通过，actual CodeReview已PASS且代码/已封成员冻结；新391观测前缀已完整独立数学封口；Full9实际运行中，完整功能及同版strict结果待验收。原schema和独立reader不变，无新依赖。

## 问题与合同

输入仍为同一帧不可变的归一化系数多面体 `P={x:Ax≤b, |x_j|≤1}`、有限方向 q、当前实际支持事务的数值候选和原严格见证池。维数为2或7；系数没有位置单位，不改变任何坐标系、观测或模型时间。原全部行、单位盒、numeric 1e-9、严格向外认证和全局端点 `U-L≤1e-9 max(1,|L|)` 保持。此机制只产生下界，不改变上界发现器、HPIPM配置或控制器。

359帧的完整620约束反例说明：严格可行不等于适合作为修复参考点。原raw在row382精确越界约3.964e-18，已有center余量约1.543e-16；沿该方向即使精确计算仍至少损失7.619e-7。进一步紧化残差不能解决这一几何条件问题。

## 选择及证明

沿旧center继续精化残差已由反例排除。无条件对每叶运行phase增加不必要成本。选择复用已有phase：先按原池计算同次upper全部去重numeric候选的最强严格下界L，再试同一State已经保存的独立恢复参考点。仅当当前实际query_slot的原认证上界U满足 `U-L>1e-9 max(1,|L|)`，且存在当前未通过strict_point的raw，其向外目标上端满足 `dot(q,raw).hi-L>1e-9 max(1,|L|)`，才按需调用原phase。此条件涵盖MIX、τ=1退到POINT及MIX输给旧POINT的情形；全部当前raw已经严格可行而上界较松时不额外运行phase。触发是候选恢复条件，最终全局端点仍使用原Frame的仿射常数和原门独立判断。

phase仍解原 `min δ, Ax-δ≤b, |x_j|≤1`，不增加松弛后的可接受域；盒保持原值，δ没有盒。不把求解器success、valid或δ符号当作原P可行证明。输出前n个binary64系数必须再次通过原 `strict_point(P,c)` 的完整行和盒向外核验；不通过即明确失败。通过后在当前State中惰性建立仅含c的独立WitnessBank，对同一次upper保存的全部去重numeric候选再次调用原bound，按已认证目标下端与原见证比较。

独立恢复池保留到此不可变P的State销毁，始终至多一个严格点，避免把新参考点与原贴边点平均。原池及其21点容量保持。每个不可变P的State至多实际调用一次phase；原空池路径已经调用的phase也同时记录为该State的恢复参考点，后续方向只复用此已实际支付且严格认证的点，不重复求解。新P/观测/RHS/版本/坐标或代际建立新State，不跨State借点。phase失败仍按原路径锁存；恢复成功但下界仍不足时由原Frame明确FAIL，不继续重试。期限、状态构造、完整核验、实际phase和后续bound费用全部计入原事务。

对任一候选r，每行残差外包上端R_i及c余量外包下端S_i仍由原认证器计算。取原向外公式 `τ≥max R_i/(R_i+S_i)`（仅R_i>0、S_i>0；否则原保守回退），则精确实数点 `w=(1-τ)r+τc` 满足每个原行和盒。输出MIX保留r、c、τ，不舍入成一个未经证明的新binary64点。向外目标下端是q·w的严格下界；比较多个已认证下界并取最大仍为严格下界。上界证书完全不变，最终全局原1e-9门仍由原Frame判断。

恢复触发只使用当前事务的上界、raw严格认证结果与原见证，不依赖tick、model、revision或行号。原phase不保证为每个近边界问题提供足够好的参考点：薄多面体、无正内余量的约束和退化面仍可能无法沿raw→c得到足够紧的见证，必须保留失败。原候选numeric门仍是候选筛选，绝不替代严格认证；数值点、δ和残差容差不能作为严格下界。

## 构建与复现

无新依赖。沿用C++17、CMake≥3.16、Eigen≥3.4、GTest、nlohmann_json、系统Python3及原固定HPIPM/BLASFEO前缀。保持 `-fno-fast-math -ffp-contract=off`、最近舍入与FTZ/DAZ检查。实现落在 `test/contact_demand_witness_offline/backend.cpp`，接口说明同步backend.hpp；数学见证器无需修改。

在仓库根设置TASK_BUILD为本轮新证据目录的tests，TMPDIR指向本轮scratch，依原[完整原生构建说明](../guides/CONTACT_WORKING_SET_NATIVE_BUILD.md)提供固定依赖前缀：

```sh
HPIPM_PREFIX="$(git rev-parse --show-toplevel)/build/terminal_nmpc_readiness_20260918/deps/acados"
export LD_LIBRARY_PATH="$HPIPM_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cmake -S src/aruco_precision_landing_cpp/test/contact_demand_witness_offline -B "$TASK_BUILD" \
  -DHPIPM_PREFIX="$HPIPM_PREFIX"
cmake --build "$TASK_BUILD" --parallel 2
ctest --test-dir "$TASK_BUILD" --output-on-failure
```

该动态库搜索路径是HPIPM间接加载BLASFEO的既有依赖合同；必须使用绝对前缀，因为CTest在构建目录执行。相关依赖的原始构建/安装仍按上述链接说明，不依赖另一个未记录的库版本。

先在未修复backend上运行新增完整359固定反例，确认原1e-9门失败；修复后用独立Fraction逐行核验620约束、phase严格点、精确MIX、目标下界和原非负上界证书。另测τ=1的POINT回退、MIX输给旧POINT、严格raw配松上界、同State多方向至多一次phase、原空池phase复用、新State隔离、重复候选、期限和phase失败。保留114/131/148/262原回归并从真实输出汇总max gap，隔离构建真实Source并完成0—359同序前缀与完整独立reader。再执行受影响集成与AGENTS要求的三包构建测试。

以下 `source_prefix` 与16.3GiB计划是旧witness版的保留复现记录；当前速度版本的实际字节及128MiB reader-only恢复另按[速度交集资源合同](CERTIFIED_VELOCITY_INTERSECTION.md)执行，不据旧预算重跑Source。完整full当前规划32GiB、complete strict当前规划30GiB，下方旧29.3GiB仅保留为当时基线；最新容量依据见[SYSTEM](SYSTEM_OVERVIEW.md)。

同序前缀管理脚本置于本轮新证据目录 `build/contact_observed_static_20261028/endpoint_recovery_20261107/source_prefix/`，复用旧前缀管理器和独立replay主程序，只消费diagnostic_7的360条保存body/velocity及原contact input。每帧须逐值核对body、velocity和确定性observation，禁止推进NMPC、plant或启动完整任务。仅在源码稳定并冻结后执行 `python3 -B .../manage_prefix.py prepare` 构建及记录身份，再执行同脚本 `execute`；准备脚本本身不等于已构建或已运行。最后reader从frame_359核验完整0—359因果链，observations/publications/full_current_problems/continuous_cells均从真实Source输出和独立reader取得，不把预计187个ready、37400个cell写成已验证事实。

新资源预检起至少48小时绝对截止，管理器总预算96GiB、scratch上限2GiB、真实可用空间底线2GiB。准备和执行预检的前缀计划新增量为16.3GiB（190帧×40,348,042B×2加2GiB报告的向上留量）；完整功能另预留29.3GiB，不能把预计量当已消费。运行中沿用96MiB待写/封口余量，不再额外持续扣一份16.3GiB。Source自身存储门应与本轮96GiB授权一致；该资源变更由对应预检任务完成后才冻结源码，不绕过Source门。全部构建、前缀及reader都处于同一预检期限和预算，旧诊断、旧回归、账本及原证据不覆盖。

局部通过不等于降落。必须另外完成固定场景完整功能评价，确认实际终端NMPC采用、捕获、首次接触及连续驻留；功能PASS后同版本执行原50ms严格时序。证据预算依据实际磁盘另行预检；全部旧失败和账本保留。
