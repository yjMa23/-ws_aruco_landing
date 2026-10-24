# 原因果工作审计：完整证据闭合，尚不能授性能改动

2026-10-25，父0939051。[理论](../reference/CONTACT_CAUSAL_WORK_REQUIREMENT_AUDIT.md)/[BUILD](../guides/CONTACT_CAUSAL_WORK_REQUIREMENT_AUDIT_BUILD.md)先冻后实施。只读原lossless owner journal实际251/十二worker/47657记录及冻结代码；未运行源、solver、观测、controller、新窗或cal/test。原停止源和所有候选保持STOP。

两个复制读者报告逐字节相同，3270218B/SHA463e747eed678a641f31a6b2253b50151081c23d9364aa81edd29082e5701a7e，是同一审计算法的隔离复制。完整3012分区帧因果链每一段为原整数纳秒，逐行分段和等于taken−scheduled；原物理/计算时钟和predict whole_s保留。275个193实际P按完整binary64散列/版本/spec/171样本与原模型逐一核对，原独立数学报告SHA1248b0cc…17997及原流历史SHA保持。

| 原实际事实 | 审计结果 |
| --- | --- |
| 193最后完整父解码 | roll owner2/count3，95.515614ms>50 |
| 193在49/50ms前完整解码 | 5/12、6/12 |
| 251次H0发布超过50ms | 16次，全部保留 |
| 3012分区帧worker computed/父decode超过50ms | 286/295，全部保留 |
| 原初始化步骤 | 1929，含十二份100和yaw250新代，不与并行时间相加 |
| 原完整parent/启动 | 12663.107953/19.674871ms |
| 193已请求新方向/完整200cell | 均未执行，时钟null，不记0 |
| 原支持/LP | 2738/290，cap事件记录992/124，余1746/166范围保持 |

原200..246长失效、247..249 yaw新代不足4个观测不产生完成结果、250新代初始化均保留。所有原十三进程exit0，不把局部owner_complete/H0或安全拒绝当预测/着陆成功。

新增只读查询依赖推导逐owner核原193控制包、cap叶唯一标识及冻结两个调用点：275叶当前p/v/a正负共1650次；272 harmonic叶系数四向共1088次，总2738；其中96次系数查询没有触发cap变化，故cap事件仅记录992。aggregate余166个native仍不能整体归为当前LP。关键roll owner2的29叶全harmonic且29份cap覆盖全部116次系数，故该分区余174次当前支持对应34次native可精确分出，但时间仍未知，不能把predict−cap差值当当前支持成本。

冻结代码依赖图确认：certificate_record构造原版本稀疏行池并更新emitted_rows，随后同步sink，之后才提交cap/RHS收紧与版本；直接把构造延后再读可变对象会混版。current六向支持之后才构造Taylor参考、捕获完整P并散列及记录computed；原worker把coefficient提案立即拒绝，但其numeric_point另有复制。ProposalView.problem/augmented_problem是const引用，不是每次复制完整P。原14MB必要cell夹具DOM128.916761ms来自另一事务，不能当该源的P更新时间，更不能与其95.515614ms拼成一条实测链。

关键分区原predict84.654809ms，cap已记录支持25.595586ms；两者差额不含明确的独立构造/codec/当前支持分段。certificate/result_json构造、同步callback/pack/Writer/write、当前支持及native准备等独立成本仍null，不能按字节数/源码次数/剩余时间承诺足够收益。此次审计通过，但性能推广决定STOP；下一CONTACT_CAUSAL_COST_DIAGNOSTIC/BUILD已实施前冻结，尚未实现/执行，只允许一次有界插桩诊断分离具体未知量，不调codec/线程/槽/精度/门或重复找快样本。

历史完整清单覆盖19个原输入中的17个；receipts.jsonl/publications.jsonl未被原inventory收录，此缺口保留。其当前SHA616b0e26…475fe/248d5225…6d597首次固定于本次审计前，不称20261024已记录SHA、不改原清单；publications全部payload字段逐条同历史已SHA固定的clock251发布，clock仅多真实post-flush字段，receipts193每owner与原cost_diagnosis逐纳秒重算一致，其余251仍与原worker/发送/发布钟闭合。不能把此交叉核验夸成从前已有全文件SHA。

初轮读者在全流读取前错误要求pre-flush发布文件与post-flush最终时钟全对象同一，两份失败日志/初冻源保留。查原冻结run.py后修复为全部payload字段严格相同、clock仅多flushed_ns且不早于prepared，真实49/50ms门不变；补三schema单测、重冻reader_repair后两份全流审计通过。没有更改原数据/时钟/门或执行原失败源。原首次清单覆盖预检失败和所缺两文件身份诊断也有工具输出，缺口未掩盖。

两树最终20Python，13旧读者模块/11旧源安全门及全仓三包791零错误失败跳过通过。覆盖整数时钟/49与50边界/late H0/负时长/错序错代/非有限/缺失/跨运行拼钟/支持计数与未知native分项/pre与post-flush字段/少末帧，以及1764B真实停止推广fixture。所有共享C++/旧默认构建/solver不变；初冻1079文件/11310保护身份、修复快照1079文件均保留，成功审计后核心audit.py与修复快照同，后置只有fixture/测试/只读计数/文档，全部原始证据不变，所有作业终态。

新完整窗口、观测发布/交接/命令采用未执行null，source/adoptable/fullgoal=false。旧110−假定50=60<Tc100，必要cell非连续可达可采用窗。原因果源50ms所有初始化/更新/长失效重捕获/支持包络必要输出、四态交接Terminal NMPC实际命令原plant接触反弹连续驻留恢复、五场景/未见controller/失配非对齐/公平baseline仍未验收；原约5m/30s/5mm/Tc100/39或42/solver/接触/GT及仅离线保持，失败非物理不可行证明，不以WAIT/安全退出代成功，不push/reset/clean/删除证据。
