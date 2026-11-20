# 第5次观测驱动STATIC完整验收（2026-11-05）

当前结论：**诊断已完成，完整功能FAIL，actual-strict未运行，完整MPC研究Goal未完成。** 原任务、即时Source读者和失败后完整独立评价均已自然退出。本轮按用户“失败即停”结束，没有第6次或失败后自动修复。

## 实际结果

`diagnostic_5`在tick262/model1013.1首次报告`GLOBAL_ENDPOINT_NOT_TIGHT`。axis2（竖直位置）/group3/sign+1/τ0.16的U=0.006652371183823721、L=0.006652369612346404，U−L=1.5714773171984775e-9，大于原1e-9；lower leaf91。这是预测端点上下界差，不是实际着陆位置误差。底层数值根因尚未复现，不能据相同错误名认定与第148帧axis5/group1/τ0的故障相同。

| 项目 | 本次证据 |
| --- | --- |
| Source请求 | 263（tick0—262） |
| 即时独立核验通过的发布 | 95，最后tick261 |
| 诊断实际控制命令 | 262 |
| 计划/终端命令/NMPC求解请求 | 均0 |
| 捕获/首次接触/连续驻留 | 均未到达 |
| qualified命令 | 0 |
| 完整功能/phase goal/full offline goal | 均false |
| actual-strict | NOT_RUN；功能失败，未准入 |

本次完整case实际越过114、131、148三个历史失败点，各自即时独立回执均为VERIFIED_DYNAMIC_SOURCE。tick200—246共47帧等待当前观测，tick247—249共3帧等待yaw重捕获；这50帧均未ready且未failed，tick250恢复发布并通过独立核验。旧四次FAIL不改判。

## 独立评价与最终身份核对

原binary和即时proof worker于UTC2026-11-04T18:05:07正常exit0，完整失败前缀已保存、版本未变；这不代表功能通过。原runner随后自动运行完整独立评价，于UTC18:59:06.099792自然exit0，实际数学评价耗时3237.856731310021秒：

- Source阶段FAIL：`tick=262 record=source_frame_end axis=None ProofRejected: COMPLETE_NONFAILED_SOURCE_FRAME`。
- Upstream阶段FAIL：`ORIGINAL_UPSTREAM_TASK_DID_NOT_COMPLETE: GLOBAL_ENDPOINT_NOT_TIGHT`。
- Physical阶段PASS仅表示13,100个原命令驱动物理步的数学回放通过；最小足端间隙3.626018894024939m，首次接触为-1、触后步数0、首次接触窗false，不能据此前缀PASS宣称着陆通过。
- NMPC、capture、continuous均NOT_REACHED；capture/first_contact_window/continuous_dwell均false。
- `offline_static_diagnostic_complete=true`、`offline_static_functional_pass=false`；strict_timing_run_complete=false、static_realtime_gate_pass=null。总驱动于UTC18:59:07.925832以exit1结束，正确反映功能失败。

最终只读核对重新哈希全部4,543个冻结依赖及2,547个原始case成员（2,354,467,492B），与独立报告及已存case身份完全一致；检查原失败数值文件、报告/读者/日志SHA、5行原账本、旧4行前缀SHA和strict未运行状态全部通过。该核对只确认身份和失败记录完整，不授予功能或数值资格，也未重跑数学读者。

## 运行边界与实现验证

用户明确批准“追加第5次完整STATIC验收，并在功能通过后运行同版本actual-strict；从新资源预检起最多6小时、证据仍限12GiB，失败即停”。预检UTC2026-11-04T16:56:52.327790起算，截止UTC22:56:52.327790（北京时间2026-11-05 06:56:52）。实际运行及独立评价在原期限内结束；末次容量检查PASS：持久9,295,583,453B（约8.66GiB）、scratch0、可用9,408,917,504B，原12GiB持久cap及2GiB余量保持。本次停止原因是数值门失败，不是时间或存储限制。

执行代码为2cfc575，包含ad7e136精确中点修复。仅增加第5次准入分支，固定旧4行账本SHA与149观测/38发布/10450问题/7600cell及114/131/148反例；旧第四授权不能追加，第6次拒绝，strict须同版本且独立功能PASS。原HPIPM、1e-9、100次换基、误差集合、种子/初态、观测缺失、30秒模型预算、50ms来源门及全部物理门未改。

运行前47项runner/admission、156项相关Python、63项当前C++及三个ROS包791项测试全部通过；独立六文件审查PASS并独立执行6项新增边界。首次3项测试放错类的收集错误、修正后的正确RED及全部GREEN日志均保留。未变的receipt guard30项证据、旧完整连续fixture及控制适用性证据在核对源码身份后复用，没有重跑。新149帧Source证据经完整数学复核及输入身份核对后准入。以上模块通过不代替本次完整功能结果。

## 证据入口

原运行根：`build/contact_observed_static_20261028`。

| 文件 | 用途 |
| --- | --- |
| `diagnostic_5/run_summary.json` | 最终功能/阶段/未运行字段 |
| `diagnostic_5/functional_acceptance.json` | 完整独立评价及原始身份清单 |
| `diagnostic_5/functional_evaluation_process.json` | 读者命令、自然退出、期限及报告SHA |
| `diagnostic_5/acceptance_case_identity.json` | 2,547个实际原始成员 |
| `diagnostic_5/source/frame_262/axis_2.cpj` | 新失败组原始上下界 |
| `acceptance_fifth_20261105/failure_observation.json` | 失败数值和对应原文件身份 |
| `acceptance_fifth_20261105/terminal_audit.json` | 最终只读身份/账本/资源核对 |
| `acceptance_fifth_20261105/execution_exit.json` | 唯一diagnostic退出1、strict未启动 |
| `attempts.jsonl` | 原账本5/5；旧四行逐字节保持 |

关键身份：

- 主ELF SHA256：`81dd13fc66d1f192c7f408be009d6284b04d374692d77841553b17277a9d982f`。
- 冻结摘要：`d516099f8ed7824113e2b6bc5c20a03dafb20ef3c8b3f12fa0e834897397874f`。
- 原case身份：`21ed99048ed6077b89fb88a20135d372c8c4f7ae2223b46f30a896a670647790`。
- 完整评价文件SHA256：`ae3654a8ebc67030830be1b8be834ff88c496fb8b2a3d5679bccd35e723ded3b`。
- 最终核对SHA256：`f1939803bdced22759cd47a5209ac23bdc131c3f4ee178b7d013c8f16f823a23`。

## 第262帧保存见证的只读分析

在视频交付后的只读分析中，原 `input.json` 与 `axis_2.cpj` SHA仍匹配失败记录。直接解码记录、追踪代码并对保存的点作精确有理数代数检查，未调用求解器、Source重放、完整数学读者或新验收，也未修改算法。

- group3的U、L均由global leaf91决定，对应model93、owner3/local30、revision79。U来自本叶直接6行非负证书；当前支持报告`kNumericOptimum`、1次pivot、未调用native backend，与148帧的退化换基表现不同。
- lower使用`MIX`，保存τ为1.576205600258499e-5；raw点逐值等于本次upper numeric/fallback primal，center逐值等于同帧group1的backend primal。精确目标损失1.5713711089816667e-9，占报告gap约99.99324%；保存sparse U与raw精确目标之差仅7.416040962319058e-14。
- 完整424原行加14个unit-box行中，raw精确违约仅row358和row406，分别约2.186e-18、4.760e-18；center对应余量约1.949e-11、1.321e-12。保存MIX点对全部438行精确可行，最小余量约1.606e-17。该结论不把raw数值点当作严格下界，也不更改1e-9门。
- 生产日志没有记录决定τ的行及该行外向区间residual.hi/slack.lo；因此仍不能区分这些量对生产τ的具体贡献，未复现完整生产路径、未验证修复。

独立只读审查确认，授权后的最小复现可先固定完整P、q、constant、raw、center及6行证书，执行单个`WitnessBank.offer(center) → bound(q,raw)`，记录决定τ的逐行外向数据，再核完整约束、证书和原gap门；无需先运行LP、Source前缀或plant。若进一步追查raw生成，必须恢复原持久状态与查询次序，不能用冷启动替代。

机器可读证据：`acceptance_fifth_20261105/saved_witness_analysis_262.json`，SHA256 `c97438039d76c87929d5321b24b8daf0208dc452cbd7b10c60ec6d8094bacb2a`。这次分析只缩小下一步范围；第5次FAIL、strict NOT_RUN和完整Goal未完成保持。

## 当前效果回放

按用户要求生成20秒、1280×720、30fps离线视频，使用第5次保存的13,100个物理步，模型时间覆盖0—13.1秒；首尾为静帧，机体与甲板外观为示意。停止时质心距板3.861316961m，最小支脚离板3.663402580m；未触板、未驻留。它是保存轨迹回放，不是仿真软件录屏或完整降落证明。

视频为`acceptance_fifth_20261105/replay_video/mpc_current_static_replay.mp4`，原始数据与视频SHA见同目录`video_provenance.json`。已检查关键画面、视频参数与整段解码。

## 后续边界

本轮已按失败停止。尚未授权第6次或失败后的自动修复。若用户决定继续，最窄后续范围是依据现存262帧状态和原始CPJ独立复现根因，给出最小修复与针对性回归；不得放宽门限，也不能把局部修复当作完整任务通过。新的完整验收需另行明确尝试次数及资源预算。完整研究Goal还包括后续场景与全链路验证。
