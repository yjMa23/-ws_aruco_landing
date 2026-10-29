# 观测驱动 STATIC 功能诊断执行合同

本文件落实用户 2026-10-28 Goal，旧候选已用1/2、剩余1不变；仅接线、因果传感器和 test-only 调度，不新增支持/收缩算法。成功必须同一新轨迹功能通过，再以冻结版本真实运行严格时序。失败与未覆盖证明按事实保留。

## 输入域和现有数学

使用 controller_development_static_1100000001、seed=1100000001、20 Hz、1000至1030秒，原六轴噪声和全部丢失规则。机体初始 COM=(.04,-.025,-5)m，原姿态、14.715N缓存与原控制/增量/HPIPM配置不变。传感器仅接本次连续plant在图像时刻的body-origin真值，输出原相对NED平移和含噪deck-up→NED姿态；控制器获得这些观测与同刻exact-odometry估计，不能接deck GT、未来相位或独立评价。

令首个有效图像时刻为t0，首个body位置/速度为b0/v0。原保留strip坐标为：
q(t)=relative_observation(t)+body_estimate(t)-b0-v0(t-t0)。
支持预测位置回到NED时加b0+v0(t-t0)，速度加v0。所有区间运算和噪声外界复用原 retained_halfspace/persistent Axis 路径；这在同刻exact odometry域抵消当前body运动，不将world观测重复补偿实际速度。角度转换、unwrap及失帧重获规则保持。外部真实像素、检测、状态估计误差及模型失配尚不在此域。

每帧持有当前Axis ProposalView副本，只有完整predict成功且与当帧retained叶人口一致才进入global_position_publication的prepare/transact/envelope。以实际samples/revision/observed/leaf核同当前P，保留旧固定171样本入口默认含义；不得借旧193身份或归档支持值。复用原端点±p支持、完整P证明、紧致门、160ms物理弦/secant、200个5ms cell与四误差球；原参考和误差集合不修改。observed!=origin时不能伪造age0。

新来源必须以当次完整证明/身份接入，不能冒充KNOWN_SYNTHETIC或旧统计校准SHA。若缺完整集合、horizon或受支持的来源注册，明确拒绝并保存最早失败；仅证明计算完成不授予采用或实时资格。四球使一般窗口为空也是真实失败，不缩球。

## 最小模块接线与时钟

新增test/contact_observed_static_offline，复用normal_slew生成任务的最终适配层；不改被生成器核SHA的common原文件。source接图像时刻body位置/速度、tick和当帧日志路径，返回当前均值/集合/证明与状态。harness持有真实plant、实际previous、owner及NMPC私有历史，逐周期调用source后驱动原窗口/交接/控制。未ready允许原安全等待；明确数学/来源失败终止并封口，不伪造命令。

diagnostic模式显式zero_compute_delay_assumption=true：计算期间暂停model_time，保留真实compute_wallclock、原采样/丢失/年龄规则。只在专用目标适配耗时期限，不全局替换单调时钟，不放宽数值/物理门。应用计数使用diagnostic_command_applied，qualified adoption始终0。
strict模式计算期间按原已采用缓存推进plant并产生实际观测，返回后核原时效、当前可达性和剩余100ms窗口。功能通过前不启动strict；重放不算strict任务完成。

捕获5mm、path39/terminal42、物理首触[Tc+20ms,Tc+900ms]和连续100ms驻留分别评价。旧Trace.finish捕获失败不得由触后评价覆盖；局部±2e-9条件证书不等于完整任务的连续证明。静态法向续控对非零预测速度/倾角的拒绝保持，不能将含噪估计归零。

## 资源与执行预算

所有新build、TMPDIR、证据位于build/contact_observed_static_20261028（/home分区）；旧/root与/var/tmp输入只读。12GiB为经验规划，不保证压缩率：源日志4、控制轨迹2、构建1、身份日志1、验证scratch2、保留余量2 GiB。聚合持久输出最多8GiB，验证scratch最多2GiB；每次请求/完整记录前需考虑单条最大16MiB、在途输出及封口，并检查至少2GiB可用。触门后停止请求并保存完整前缀及BLOCKED_STORAGE，不能删慢记录。

preflight.json记录写入/fsync检查、当前可用空间、开始/8小时截止时间、HEAD和依赖。最多3次完整功能任务（首次+2次实际最早根因修复）；通过后1次strict。接口小测试不计完整任务，不作为功能通过。

## 执行顺序与验证

1. 新源先测当前body运动抵消、固定噪声/丢失、样本/版本不一致拒绝；保留原支持数学测试。验证不读旧预测作本次来源。
2. 在最终生成层接当前状态、source和诊断时钟；小测试检查真实previous连续、失败不采用、诊断与严格标记不能混用。
3. 仅一次隔离构建，复用build/contact_normal_slew_mpc_20261016/build_configure_argv.json的全部冻结参数，更换-S为新入口、-B/runtime为本轮目录；配置与完整命令保存到本轮目录。TMPDIR设为本轮tmp。新CMake链接既有source库与normal任务依赖，依赖版本沿用各原构建说明，不下载或升级。
4. 固定入口run_static.py --mode diagnostic启动原5m/30s任务，保存逐请求输入/来源/返回/生成/施加/next-state身份和耗时；到成功、明确失败或30s结束。独立读者核同一轨迹，不拼旧证据。
5. 功能通过后冻结代码、二进制与配置，run_static.py --mode strict真实执行一次。否则保持strict NOT_RUN，按有界修复/停止条件处理。

每轮报告offline_static_diagnostic_complete、offline_static_functional_pass、strict_timing_run_complete、static_realtime_gate_pass、capture_pass、first_contact_window_pass、continuous_dwell_pass、source/NMPC/whole耗时与miss、diagnostic_command_applied_count、qualified_command_adopted_count、first_blocker、full_offline_goal_pass=false。未运行项目填null/NOT_RUN。

## 第1次实际任务后的根因修复：限定离线来源消费接口

第1次任务确实推进5000个1ms物理步、101个传感器帧，到1005秒完成当帧完整数值出版，随后因未注册消费合同终止。不是数值算法先失败；原source/owner/axis证明和前缀均保留。新增接口只补这个最早根因，独立读者须先验证本次集合/连续四球/运动界，不能由ready布尔值授予资格。

共享guard新增显式kOfflineObservedBounded用途及kOfflineBoundedContinuous四渠道scope。它只在synthetic clock、exact-image-time-odometry域接受可信loader传入的当帧validator；原统计SHA字段必须为空，不套旧统计球下界。validator持有独立读者核验后生成的immutable receipt，必须逐字段绑定packet的观测/序号/版本、mean、四球、运动界、共同coverage与artifact身份；任意失配或异常清空缓存。receipt文件SHA仅作身份，验证器本身必须已检查源证明链。其他purpose禁止此validator，runtime仍拒绝；不以采样GT误差代替集合证明。

ContactWindowTask/ContactTerminalCandidate只增加末尾缺省空的validator参数并向guard传递，原调用不变。新增明确estimated轨迹合同OFFLINE_OBSERVED_BOUNDED_ESTIMATED_NODES，保持known_synthetic=false，现有精确节点身份、年龄/全时域、当前状态可达性及NMPC门保持。该用途不使用统计误差降为零的nominal分支，不授实时/采用资格。新Source的每帧独立receipt绑定相同mean/集合后才能经forecast适配器进入原任务。

验证先以小范围GTest复现缺少新接口的编译失败，再测试无validator拒绝、旧用途不能注入validator、错误/异常receipt拒绝并清旧缓存、合法离线receipt仍不能runtime qualified、旧统计标签不能借新用途。共享guard既有回归须保持。上述模拟receipt只测试信任边界，不能当本次source证明通过；第2次完整任务必须使用真实独立源验证结果。

## 两小时局部复现与实现缺陷修复续期（2026-10-29）

用户明确同意“追加2小时定位与修复”。资源预检重新PASS，write/fsync/readback通过；本轮所有新产物位于 `build/contact_observed_static_20261028/local_precision_reproduction_20261029`，沿用原聚合8GiB/暂存2GiB/可用2GiB停止门。登记开始 2026-10-29T14:32:59.350717+00:00，截止 2026-10-29T16:32:59.350717+00:00，真实墙钟等待不自动顺延。原preflight与Goal文本原件/失败均保留；本次授权及新预检见该目录extension_preflight.json，原Goal附件追加同一授权记录。

本轮只局部复现tick114最早失败和修复确证的确定性实现缺陷，不新增支持/收缩/求解策略，不改变HPIPM配置或数值/物理门。原完整功能任务2/3、strict0/1、性能候选1/2不重置；局部重放不是完整功能任务，也不授任何来源/控制/接触资格。尚未确证缺陷时不能调容差或添加重试冒称修复。

1. 从原frame114/input.json提取同一轴4全部89叶，复用原owner分区、prepare/transact/Backend/Frame和原静态库，写新路径、核对实际U/L/tight。验证目标：同一错误可复现，不采用人工缩减行集或新LP策略。
2. 分解原实际最终证书与严格点的精确gap，并检查现有family/点/证书是否因索引、版本、缓存或数值score筛选被漏用。只测试具体假设，不重复全链/193实验；验收为给出解释实际失败的可复现实现缺陷，或明确哪些项属于原求解精度限制。
3. 只有确证缺陷后，先以最小红例复现，再在共享根因处修复、运行受影响小范围验证，并在原隔离构建验证。若需要更换求解策略/配置或放宽门则停止另报；不启动无根因第3次任务。原功能/同版本actual-strict成功定义不变。

### 已确认的Source持久查询接线缺口及修复合同

原Source捕获当前完整P后，调用默认冷Backend，未连接已经完成predict的Axis::support_current；这丢失本次实际持久query_slot的basis/数值提案。局部重放以同一89个当前P逐字节核同，旧冷路径精确失败，而既有持久接口经原重优化、phase/MIX和全P严格见证后四组全部通过。因此只为Source显式接入这个已有接口；原prepare的默认冷行为保留，不变更HPIPM、模型、集合或紧度门。

Source按assignment原成员顺序保存当前input模型的只读引用；回调仅在同轴同步transact生命周期内使用，逐个原leaf/samples/revision/observed、代际和完整P核同，再调用Axis::support_current。原Backend自行处理本次raw/numeric及稳定box位置，provider仅对signed dual副本做物理行→增广P行映射。原始raw与完整元数据必须记入CPJ，独立读者须依据已核bootstrap的m0/init验证映射，不能信任producer声明或使用旧固定样本差。物理输入/观测因果与所有原资格字段保持；Source重放只验证接线，不能称命令驱动新完整任务通过。

## 六小时剩余验收续期的显式选择合同（2026-10-29）

用户明确同意从新资源预检PASS开始追加6小时完成剩余验收。原`preflight.json`及两小时局部修复凭证均保留；runner只新增可选`--preflight PATH`选择本次续期凭证，省略时仍使用同一`--run-root/preflight.json`及原默认期限合同。显式凭证必须位于解析后的同一run-root内，`run_root`必须核同该根目录，`status`必须为`PASS`，`scope`必须为`USER_APPROVED_SIX_HOUR_REMAINING_ACCEPTANCE`；`start_utc`和`deadline_utc`均带时区，开始时间不得晚于当前时间，截止时间必须为开始后6小时且当前未过期。无效凭证在创建输出目录、登记次数或启动任何子进程前拒绝。

本次凭证为`build/contact_observed_static_20261028/full_acceptance_20261029/preflight.json`，开始为2026-10-29T15:59:50.712287+00:00，截止为2026-10-29T21:59:50.712287+00:00（北京时间2026-10-30 05:59:50.712287）；不从runner启动时重新计时。

同一run-root下原`attempts.jsonl`继续累计，当前完整功能任务已用2/3，本次若启动即为最后第3次；续期不新增次数、不重置strict0/1或性能候选1/2。启动manifest和对应registered行保存实际读取的凭证路径、SHA、scope与期限；原资源门和运行中截止停止门保持。选择六小时凭证不授予功能或物理通过，strict仍须独立满足原功能通过前置条件。

最小实现仅改`run_static.py`、`test_runner.py`与本合同：先用小型fixture验证显式续期可越过已过期的原凭证并登记第3次，再验证跨根目录、非PASS、错误scope、无时区/非法/过期时间、非六小时时长和第4次均在启动前拒绝；红例确认入口缺失后实现并运行全部runner边界测试。小测试不运行完整降落任务，不改原功能/物理判定，也不计真实完整任务。
