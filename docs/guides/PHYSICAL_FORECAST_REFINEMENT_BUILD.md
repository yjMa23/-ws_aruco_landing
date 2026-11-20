# 物理预测外包构建与验证合同

2026-11-09，规格先于实现写出；当前已实现并完成组件构建/严格核验，新的真实Source资格与完整验收尚未完成。理论见 [物理覆盖及严格证书](../reference/PHYSICAL_FORECAST_REFINEMENT.md)。本文件不能作为已通过证据。

## 依赖和数据流

沿用 C++17、GCC、CMake、Eigen3、nlohmann-json、OpenSSL、原 acados/HPIPM/BLASFEO 快照及 Python3/mpmath；不新增生产数值依赖。现有精确版本、冻结快照、生成 solver、全部 CMake 参数和安装/环境说明沿用 [完整冻结构建](OBSERVED_STATIC_RESERVATION_STORAGE_BUILD.md)。SciPy/HiGHS 只用于保留的诊断，生产不调用。

数据流：原 Sensor 历史 → 原 persistent Axis 和完整 P/四组证明 → 按需物理 bin 构造/原 Support 提案/严格 dual 外包 → 单一 C2 与200cells → 原 world 补回 → 原 Source 封口 → 独立原 P 审计和新增物理证书审计/实际 qhat 缺陷审计 → 新参考 receipt → 原 Builder/Window/Candidate。全部新数据必须绑定同帧、axis、generation、leaf、revision、样本数和原输入身份。

建议最小落点是 observed-static 下独立的纯数学 refinement 实现及读取 helper，Source 仅负责请求、调用和现有 journal 落盘；source.cmake 链接原库，不修改共享数值求解器。原 receipt schema、版本清单、数学 helper 依赖及 archive inventory 必须显式包含新增证据；不能用旧资格的 hash 一致冒充数学资格。旧原发布和全部历史保持。

### 生产纯数学接口与证据布局

纯C++ helper落为 `physical_forecast.hpp/.cpp`，接收本帧完整 input、六轴本代 Measurement 历史、现有emit与admit回调，返回strip参考/完整连续publication及点区间摘要；它不持有Sensor、控制状态或资格。其基础查询顺序固定为 `(tau,derivative)=[(0,0),(.45,0),(.5,0),(.55,0),(1,0),(0,1),(.5,1),(1,1),(0,2)]`，每项按负、正方向输出。谐波平移额外64bin仅查询 `(.5,0),(.55,0)`。32区间的0/.5/1位置中点继续确定同一个C2参考；64结果只收紧位置锚误差。

每个不可变问题的行序为完整原P、16圆面、2bin面、全部本代观测的正负中心条带；仿射只用完整原二变量P。Support补入的显式box行在证书中可消去并以原unitbox完整残差重新认证；原P的已有box行保持。最终序列化上界必须由实际保存的非负稀疏证书重算，不能保存较宽证书却声称另一个更紧返回值。basis/后端回退只作提案，每次记录真实status/pivot/native计数及必要失败信息，不用数值status删bin。

新证据追加既有source.cpj的显式 `physical_refinement_begin`、逐bin `physical_bin` 和最终 `physical_refinement_end` 记录；每条绑定axis、原model/key/revision、bin数量/索引、原行数及确定查询顺序，保存实际非零原行索引/权重和严格上界。两种覆盖分别构造，不跨P共享缓存。result.json新增独立physical_refinement块，旧publication/strip_mean/current_mean字段保持原算法值。不得增添旁路raw文件绕过archive固定inventory。

Source适配在纯helper成功后，沿原操作次序对新strip参考补回world mean并调用原world转换。生产helper先保留原L1姿态球；独立reader在核原P、新upper、完整cell及同组实际qhat/Eigen缺陷后，才在新receipt中使用严格ZXY球。新qhat只生成一次。独立数学不得把producer的“verified”标签当证明；全部原P/见证/全局门仍核，新覆盖逐模型/全部闭bin核。稀疏dual只省略零权重，不删除旧约束；独立验证每个实际非零项对应的原/新有效行、全维残差和pad，并在固定完整反例上对全部重建矩阵作独立全量核验。生产证书可以由原input/完整历史/确定行规则重建，不能要求复制32/64份原P。

### Source按需调用与world封口

`Source::step`最后追加 `bool physical_refinement=false`，构造函数原默认预算不变。每个新frame/result及其`source_frame_end`保存`physical_refinement_requested`，只表示本次请求；默认false完整执行原路径。只有本帧原完整P、四组证明及原strip/world publication已经完成、ready=true且未failed时，请求true才调用已审纯helper。缺图、历史/yaw重获未ready或请求false不调用，不继承任何旧精化，也不能凭请求位声明hold/ENTRY合格。

Source调用同一生产封装`append_physical_refinement(frame,anchor,build,emit,admit)`：build接本帧input和六轴本代历史，emit/admit接既有Source真实回调。封装先核helper summary的schema/origin/observation_sequence与frame逐值一致，再从新strip mean按原binary64次序计算`strip_p+(body0+v0*(origin-t0))`、`strip_v+v0`，调用原`to_world_publication`保存显式rounding。全程计入原step单调耗时及预算，不能使用no-op资源回调或绕开原存储门。

新增独立block字段固定为`schema,origin,observation_sequence,strip_mean_pva,point_bounds,summary,world_mean_pva,coordinate_rounding,world_publication`；旧`publication/strip_mean_pva/current_mean_pva/world_publication`原字段不改。world成功并再次通过admit后，emit唯一`physical_refinement_end`，其去除`record`及Source附加的tick/episode/frame_id等元数据后须与block逐值相等，随后才把block挂入frame。helper begin/bin仍由同一Source::emit附加原身份。任一计算、身份、world、FENV、admit或emit异常原样进入原Source fail latch，不签发refined receipt、不静默降级；失败result封口去掉独立block。end本身不是Source成功：后续原封口/预算/IO失败仍令整帧失败，独立reader必须同时核完整非failed frame及end。

这层只做strip/world L1外包，不产生qhat、ZXY改进球或注册标签。测试直接调用同一封装，使用已有纯helper结果或轻量完整200cell，不启动完整Source前缀；覆盖默认false、未ready/failed、旧字段不变、实际舍入残差、唯一成功end、错误/预算/emit传播及无partial block。SourceOnly/harness的因果flag、完整真实Source资格及任务接线由后续独立闭包完成。

## 实施顺序与测试

1. 冻结本理论与构建合同后，复用已审原型的确定公式；先做完整旧 P/双方向/32闭bins/观测及圆面的固定用例。复现数值失败及 near-boundary，不依赖特定 tick/model/行号分支。
2. 原 Support 的不可变 bin basis 仅作数值提案；独立 Fraction 核原/新完整 A/b 与 unit box 上界。构造错行、漏 bin、负 dual、假空、漏历史、旧 yaw 代次等拒绝用例。
3. 核单一 C2 参考、局部插值饱和/端点/不对称区间/时钟微尾/空交、world 舍入、ZXY 全路径及实际 qhat/Eigen 缺陷。新 GTest 放入现有 observed_static_source_test；Python 精确检查独立于生产 C++。
4. 用原 KnownSynthetic 模块通道实际执行 Candidate/Window；不伪造 Source receipt。下一 tick 由原模块 plant 真实推进，完整H1重基准须证明，保留原2confirm、max2、wait/recover及39/42/5mm。失败先定位，不能直接 full 重试。
5. 原完整冻结命令在新的空 build 目录执行，显式 CONTACT_CANDIDATE_RESERVATION=ON；完成所有受影响目标及其注册数学/接口测试，不能只 configure 或只 build 单一 executable。随后依 AGENTS 执行受影响和全仓构建测试，保存完整命令/环境/退出。
6. fresh 同序真实 Source producer至少0—359，并覆盖 floor请求的新增数学分支；随后原完整独立读取器核所有旧证明和新证书。新 SOURCE_ONLY archive须从创建声明临时raw，真实producer自然0→全字节gzip回读/SHA/CRC→seal/目录fsync→只释放本次临时表示→READY→数学reader；不得压缩后删除旧/失败证据。
7. 以整帧实测耗时和真实证据字节重新做两分区预检，覆盖完整功能、完整strict、独立报告、视频、scratch与free floor。原账本追加新序号；只在真实功能PASS后同ELF实际strict，最后由本次真实状态渲染和全解码验证视频。

## 可量化验收

全部原4组严格上下界仍满足原1e-9；每个谐波保留叶32bins完整闭覆盖，谐波平移.5/.55位置方向另有64bin完整覆盖并与32区间取交，仿射保留完整二变量P；每个新upper独立完整约束核验；200连续cells/201dense/21coarse/H1不变。两种覆盖分别从原P构造，不混合全部bin面或追加32+64两套中心条带。不能将平均/中点/数值status当strict witness、lower、empty或Bound。每帧完整生产计时必须含按需精化和必要编码/输出，50ms资格单独报告。

完整功能验收必须由原独立评价器确认接近、实际NMPC求解和命令采用、捕获、首次接触及原连续驻留。数学原型、必要筛查、模块测试、Source资格或程序正常退出均不等于功能PASS。实施完成后在此补实际可重现命令、文件及结果路径，同时更新SYSTEM/NEXT；当前状态仍为未实现。


## 本次隔离构建与组件事实

完整冻结argv沿用上述构建合同，在新的`final_source_build_20261109/build`实际configure并构建Source及完整harness；最终受影响目标为原7个observed测试、新entry测试和4个demand测试，Source内含物理helper与codec。精确命令/环境/实际退出分别保存在[构建过程](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/final_source_build_20261109/configure_process.json)及[受影响检查驱动](../../build/contact_observed_static_20261028/endpoint_recovery_20261107/final_acceptance_20261109/run_affected_checks_v2.py)。驱动写入x模式证据，复现应选新的空证据目录，不能覆盖已封文件。

本轮106项C++、7项数学CTest、465项Python及仓库三包791项检查通过；新entry目标初次缺原snapshot.cpp的链接失败保留，补该唯一依赖后通过。新增交接日志/握手读取接线将另做受影响复核。原完整C++保存样本的14,723个bin/180,790严格上界及200cell/world/实际201qhat，经当前Python读取实现126.226742373秒核验通过；这不是Source::step前缀或完整任务资格。Source实调用使用真实admit/emit；离线caller预算600秒仅为计算保护，公共默认60秒不变，同一ELF原50ms实时资格另由actual strict判定。Source1e-9门和原NMPC1e-8设置不变。

独立读取从原严格Python CPJ parser之后执行无损`physical_bin_columns_v1`解码，再核全部原P与新证书；CPP converter不作为重复键数学权威。视频存储的0.5GiB仅为固定原30秒任务的有依据预算，最终须实测两个输出目录总字节及完整解码，不能把合成编码样本当实际轨迹。当前尚未有新Source完整前缀、完整功能或sameELF strict结论。
