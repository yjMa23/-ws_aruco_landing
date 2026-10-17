# 因果Singer观测生产者与连续条件界验证

RUN build/contact_singer_prediction_source_20261016，基于14.68冻结T=.25/j=.02/原config2姿态模型。先理论/构建与新前瞻协议、模型/parent SHA，再实现与测试。新Producer仅消费episode/seed/epoch/sequence/连续tick和当前对齐relative pose/body位置；不读运动profile、GT、未来样本或评价器。原DeckMotionEstimator决定接纳/age，原status驱动冻结Singer KF；不重新筛选或改门。H0/NOT_CALIBRATED，无旧CA球/proof、无控制/plant。新cal/test尚未生成。

两隔离目录构建；primary首建后补条件fixture，再因夹具违反原朝上姿态/2s重初始化合同而修正并重建。首次math_primary七项中一项失败（单位姿态在NED下法向朝下、间隔不足），原test/ELF/日志/XML及外层exit1保持；只改fixture，未改原门/模型。修正后两套各7项、原3005帧完整导出/封存/恢复/独立重放通过。

封存前另加有限极大值反例，原连续flow/条件界可能产生非有限结果却未抛异常，overflow_before_guard的同一固定三输入在一项GTest中实际失败，原header/test/两ELF/输入/日志/XML完整保留。随后仅在新flow/conditional_bounds计算结果增加finite检查，溢出硬拒绝，不改变任何阈值或原模型。两套最终8项、同原五development/3005帧重新完整导出，正常五数据文件与此前两套逐字节同一。原两套保留，四套全部耗时统计保留，不择快；最终两套base+delta档案再次全部实际恢复/独立重放后8项后置测试通过。

每套原全部3005帧（278 invalid保持）、57267个coarse均值点和548127个dense均值点完整交付。coarse每浮点与父选定均值/原q/w/alpha一致。独立SciPy指数/SO3重建全部201格点，max差2.220446049250313e−16；204个四通道条件fixture独立重算max差3.469446951953614e−18，并检查满足固定运动界的解析真值路径。这些fixture/数值采样只检查实现；连续包含关系依据冻结Singer加速度衰减、二阶弦余项和SO3路径/Lipschitz推导，不把采样当证明或资格。真实端点联合事件和全运动界资格仍需新cal/test，不据本模块改52mm旧floor。

10输入（原6证明输入加选定CSV/frozen模型/protocol/合同索引）与四套各7输出literal/base+delta封存，全部成员实际写出/fsync/重读，五份完整同时恢复。每套所有粗/密轨迹的四通道逐点误差，以及五scene×21/201tau的supported/all-valid count/mean/RMSE/P95/P99/max完整保存。GT只进入独立误差评价和独立条件数学fixture的真值，不进入Producer。

新记录路径在完整生成进程中同步写显式little-endian binary64，不经过压缩stdout；压缩仅在进程结束后以preset3归档。每帧边界从读取/解析当前CSV行起，覆盖原6DoF估计、冻结Singer预测、201连续均值和两个实际二进制流/元数据输出，再另记含成本字段的第二wall；自身最后数字/换行在采样后，ofstream缓冲/close不是逐帧fsync，最后flush在进程总成本内。没有像素生成/检测或owner/control/plant，不是完整上游或WCET。四套最大第二wall为0.503372000ms；原stdout→xz的291次>50ms/max634.299069ms全部保持。

| 运行 | 阶段 | count | mean/ms | P95/ms | P99/ms | max/ms | >50ms |
|---|---|---:|---:|---:|---:|---:|---:|
| primary | input_parse_s | 3005 | 0.002337 | 0.004592 | 0.006389 | 0.015803 | 0 |
| primary | producer_s | 3005 | 0.155613 | 0.210487 | 0.324391 | 0.344821 | 0 |
| primary | through_output_s | 3005 | 0.180184 | 0.251237 | 0.426583 | 0.501363 | 0 |
| primary | through_cost_record_s | 3005 | 0.181185 | 0.252635 | 0.429362 | 0.503372 | 0 |
| reproduced | input_parse_s | 3005 | 0.002202 | 0.003339 | 0.005019 | 0.023546 | 0 |
| reproduced | producer_s | 3005 | 0.151811 | 0.177152 | 0.193020 | 0.253475 | 0 |
| reproduced | through_output_s | 3005 | 0.173097 | 0.203334 | 0.222507 | 0.301447 | 0 |
| reproduced | through_cost_record_s | 3005 | 0.174052 | 0.204362 | 0.223356 | 0.302572 | 0 |
| primary_guarded | input_parse_s | 3005 | 0.002339 | 0.004027 | 0.006249 | 0.015273 | 0 |
| primary_guarded | producer_s | 3005 | 0.155971 | 0.244941 | 0.277710 | 0.284864 | 0 |
| primary_guarded | through_output_s | 3005 | 0.178492 | 0.280789 | 0.311950 | 0.394393 | 0 |
| primary_guarded | through_cost_record_s | 3005 | 0.179497 | 0.282318 | 0.313751 | 0.395996 | 0 |
| reproduced_guarded | input_parse_s | 3005 | 0.002147 | 0.003416 | 0.004997 | 0.013477 | 0 |
| reproduced_guarded | producer_s | 3005 | 0.147889 | 0.168956 | 0.190135 | 0.264089 | 0 |
| reproduced_guarded | through_output_s | 3005 | 0.169281 | 0.195974 | 0.224914 | 0.343303 | 0 |
| reproduced_guarded | through_cost_record_s | 3005 | 0.170231 | 0.197109 | 0.226136 | 0.344191 | 0 |

原stream4+estimator11两套、冻结父Singer7、最终后置8及父隔离三包791 tests通过；prefix复用，不称新空目录包构建/未见controller。两个开发producer最终版本构建路径和所有命令、配置、源码/依赖/ELF、退出、失败、日志、SHA保存。

prospective_protocol.json冻结495cal/500test/100保留controller seed，三集合及旧namespace按整数合同不交，旧held-out数据未读取用于选择。model/scales固定取父development；cal每scene99/rank99/alpha.01、test100每scene覆盖≥.95、每episode supported≥.50，保持原噪声/profile/20Hz/30s及H≤1。协议未生成任何新数据，controller完整执行/比较/时限协议还需另冻结。后续先生成cal并封存artifact，再揭示新test，不回调模型/scale/门；不把仿真经验覆盖称真实概率。

存储：父1449源码/164档案/补充/HEAD/sole staged先核SHA；20个已完整恢复case的3919个缓存别名与不可变canonical同SHA/mode，验证全部archive后共享inode，释放1099587584B，全部路径/SHA/模式/原canonical inode保留。已实际拆分一文件/全写fsync/重读再复共享；原6缺失cache仍需14.65原helper恢复，不据receipt冒充payload。另29个本轮已封存/完整恢复重复输出共享，释放332210176B，全部数据/FAIL/archives保持。任何以后写别名前先按对应plan精确拆分；新实验用新目录。

当前仅新生产者/连续条件数学与原开发同一性验收，H0，未新cal/test/controller，未闭合观测窗口/owner/NMPC、全程误差/失配、非对齐、完整上游或公平contact。原52mm/5mm空捕获、旧Tc及所有FAIL/dirty/staged/baseline/运行禁令保持，landing_success=null，GOAL ACTIVE，无stage/commit/push。
