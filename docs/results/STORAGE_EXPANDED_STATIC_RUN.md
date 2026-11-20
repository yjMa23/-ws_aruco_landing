# 扩大存储预算后的 STATIC 完整运行

最终结果：第7次在tick359/模型17.95秒因GLOBAL_ENDPOINT_NOT_TIGHT自然停止，独立评价已确认完整功能false，未完成降落；actual-strict为NOT_RUN。预算64GiB已生效并越过旧存储停止点，本次未触发时间/存储门。

用户2026-11-07明确要求增加证据存储预算后重新跑一次完整闭环并提供本次视频。原6条账本及全部case保留；新scope只授权diagnostic_7，功能PASS后才允许同版本唯一actual-strict。失败即停，不自动修复或追加第8次。

新预检UTC2026-11-07 03:24:59.673379起24h，绝对截止UTC2026-11-08 03:24:59.673379（北京时间11月8日11:24:59）。持久上限64GiB，scratch及free floor各2GiB，保留下一记录、并行写入及封口余量。

容量估计基于第6次183个真实出版帧的最大40,021,674B：按600帧、单帧2倍增长余量及2GiB附加评价输出，新增约46.73GiB；含原15.97GiB总约62.69GiB。固定seed下实际仅362个可出版候选，按相同余量约44.95GiB。连续证明payload有512MiB/30,000段上限。独立资源复核支持64GiB/24h规划；这不是算法成功保证。

准入与存储边界先RED后GREEN；58项runner/admission、12项存储及完整214项离线Python通过，三包791项工作区检查通过。当前完整ELF已隔离构建；初始配置遗漏固定PX4源码参数，补齐与旧构建一致的固定路径后通过，失败日志保留。数学/控制算法、约5m初态、seed1100000001、30s模型预算、1e-9与所有物理/50ms门保持。

证据目录为 `build/contact_observed_static_20261028/storage_expanded_static_20261107/`，新case为同run root的`diagnostic_7/`。视频来自本次保存的物理状态，见下方链接。

当前完整ELF SHA256：9ec12db2886beaa3ea50680d2d5847ed19f49bc96ed0b89078964480943c9799；冻结版本摘要：ad3853ab857b6a8863c7c7d757b7587afb6c309cf365234dfdf0b989d7fa2b90，共4547个成员。

## 原始闭环首阻塞

360次Source请求，186次发布完成即时独立核验，359条native接近命令实际施加；终端NMPC计划/命令均0，捕获/首触/驻留未到达。最后支脚离板2.9518228417490033m、质心离板3.1498336841734584m。原始进程北京时间11:32:15—13:49:35自然退出并完整保存前缀，exit0仅表示正常封口。

第359帧竖直位置轴2、group3、未来0.16s正向端点的upper0.0077222887816023374、lower0.007721428504508965，差8.602770933724e-7，大于原1e-9门。本帧未有效发布，闭环停止；这是上游预测数学紧致认证失败，未执行终端MPC优化。原始记录将主要下界损失定位到数值候选转成严格MIX见证的环节，具体决定约束/舍入根因未复现，不能直接认定与旧262帧相同根因。

停止时总证据约21.22/64GiB，磁盘可用约52.99GiB，未触发时间或存储门。本轮不追加第8次或自动修复。原runner独立evaluate_full_static已自然完成，最终阶段结果与新视频如下。

## 独立评价与封口

独立读者UTC05:49:35—07:56:10（北京时间13:49:35—15:56:10）自然exit0，实际7593.936876秒，source/upstream为FAIL，第359帧失败得到独立确认。17950个原命令驱动的物理步与360次传感器查询重算PASS，整个物理前缀最小足端间隙2.951787346706402m；这不赋予接触/驻留资格。终端NMPC请求/求解/接受见证均0；capture、first contact、continuous dwell均NOT_REACHED，连续驻留被排除。

总驱动自然exit1，offline_static_diagnostic_complete=true、offline_static_functional_pass=false、full_offline_goal_pass=false，strict NOT_RUN。整个驱动从北京时间11:32:06到15:56:12，共15845.322434秒，早于原固定24h截止，未强停或延时。原始case身份afdaae916be401d49e7403168ed87972738e56835d5d13de9aa13eb2d45ada42。

后置检查确认4547冻结运行成员未变、原6行账本逐字节保持；旧第6次4582个case成员SHA全部不变。新case4659个文件/5611139964B已保存完整SHA清单，账本7/7；未自动修复、追加第8次或启动strict。

## 本次视频

本次离线物理状态轨迹回放，模型时间1×，零计算延迟假设；机体/甲板外观为示意，不是Gazebo录屏。H.264、1280×720、30fps、746帧、24.8667秒。四幅关键帧（含实际观测缺失帧）与全段解码通过，6个来源文件SHA与视频SHA已核。

- [新结果视频](../../build/contact_observed_static_20261028/storage_expanded_static_20261107/video/mpc_current_static_replay.mp4)
- [原runner结果](../../build/contact_observed_static_20261028/diagnostic_7/run_summary.json)
- [完整独立评价](../../build/contact_observed_static_20261028/diagnostic_7/functional_acceptance.json)
- [失败端点记录](../../build/contact_observed_static_20261028/storage_expanded_static_20261107/failure_endpoint.json)
- [视频来源与SHA](../../build/contact_observed_static_20261028/storage_expanded_static_20261107/video/video_provenance.json)
- [后置身份检查](../../build/contact_observed_static_20261028/storage_expanded_static_20261107/final_identity_checks.json)

视频SHA256：a3816c396edcd22de74446f93d8adfc3ddb91af540119829be4fecdca3d94fb9，616461B。完整降落和原50ms实时资格仍未通过。

## 第359帧失败机制复核（2026-11-07）

用户随后要求分析仍未成功的原因。本次仅读取原始input/axis_2.cpj，并用已有witness_certificate_probe回放保存的单见证；没有调用LP、推进Source、修改算法或新增完整闭环。原运行时尚未确定的决定约束现已定位，证据见[精确核算与身份](../../build/contact_observed_static_20261028/endpoint_analysis_20261107/analysis.json)。

决定叶为axis-local83/global model85/revision119。完整606行加14个盒约束均以Python Fraction对原binary64精确核算：保存center和MIX点对620行可行，raw只有row382、472两行真实微小越界，行号均从0开始。row382决定沿原raw→center线段恢复可行性所需的最小比例。

| 量 | row382的复核值 |
| --- | ---: |
| raw真实正残差 | 3.964282516101257e-18 |
| center真实可行余量 | 1.5426943503319795e-16 |
| 保存的向外认证混合比例 | 0.0282890975713838 |
| 同一线段精确所需最小比例 | 0.025053336150470888 |
| 保存MIX的目标损失 | 8.602768994832993e-7 |
| 同一线段即使精确计算仍需的目标损失 | 7.618767721682989e-7 |

根因机制是参考点选择与恢复条件不适合该近边界问题。center逐位等于同帧group1的HPIPM方向支持解，已经靠近决定约束；它不是跨帧陈旧数据，也没有最小内点余量保证。WitnessBank以严格可行点的均值作为center，只有这个点时就直接采用；Backend仅在见证池为空时调用phase。到group3，池非空、numeric与fallback.primal相同且无新HPIPM提案，沿原center混合导致下界明显退缩。全局层对决定叶请求过一次upper/lower后仍不紧致，按原门报告GLOBAL_ENDPOINT_NOT_TIGHT。

这说明仅进一步缩紧残差外包不足以解决本反例：即使所有残差精确计算，沿相同参考点方向的目标损失仍约为1e-9门的762倍。旧262修复缩紧了残差外包并验证0—262前缀，没有解决任意后续方向的参考点质量问题。本次不证明原多面体缺少足够紧的可行见证，也不证明某个替代求解策略一定能成功；替代中心/候选策略尚未实现或验证。

验证包括已有原生见证函数对完整固定输入重放，所有见证字段及端点lower与原记录一致；独立代理另行Fraction复核决定行、精确比例、目标损失及同帧center来源一致。原input/CPJ/witness.cpp的SHA在分析前后保持。最终功能FAIL、终端NMPC未到达、strict NOT_RUN均不变。
