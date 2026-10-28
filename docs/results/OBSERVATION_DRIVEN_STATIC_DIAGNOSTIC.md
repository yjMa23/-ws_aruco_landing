# 观测驱动 STATIC 本轮诊断

当前完整功能未通过；两次实际诊断均已封口，第2次止于原完整源精度门 `GLOBAL_ENDPOINT_NOT_TIGHT`。未找到可在本Goal接线授权内修复的确定性实现错误，按停止条件记 **BLOCKED_NUMERICAL_SOURCE**，不启动第3次或提前启动strict。执行预算开始2026-10-28T15:47:15Z，截止23:47:15Z；最多3次完整功能任务，计数见 `build/contact_observed_static_20261028/attempts.jsonl`。严格时序尚未运行，不授最终离线资格。

## 第1次：真实源前缀与明确失败

固定入口 `test/contact_observed_static_offline/run_static.py --mode diagnostic`，输出 `build/contact_observed_static_20261028/diagnostic_1`。由原5m初态连续施加初始cache，生成101帧本次观测与5000个1ms实际物理步，到model_time=1005.0。完整数值源在tick100出版成功，因消费来源未注册终止 `SOURCE_PROOF_NOT_REGISTERED`；未进入window/owner/NMPC消费，没有新命令采用或接触。

| 验收字段 | 第1次实际值 |
| --- | --- |
| offline_static_diagnostic_complete | true |
| offline_static_functional_pass | false |
| strict_timing_run_complete | false |
| static_realtime_gate_pass | null / NOT_RUN |
| capture_pass / first_contact_window_pass / continuous_dwell_pass | false / false / false（NOT_REACHED） |
| diagnostic_command_applied_count / qualified_command_adopted_count | 0 / 0 |
| first_blocker | SOURCE_PROOF_NOT_REGISTERED |
| full_offline_goal_pass | false |

该次完整source：101次，mean31.009594ms/P95 11.942900ms/P99 18.833540ms/max2011.594839ms，超50ms 1次。NMPC实际请求0次，mean/P95/P99/max均null。whole：101次，mean78.223696ms/P95 61.266925ms/P99 72.541171ms/max2061.865047ms，超50ms101次。全部真实计算期间模型时间暂停，zero_compute_delay_assumption=true；不能换算实时资格。

独立物理前缀重算核101帧当前body输入、初始cache/previous及5000步连续状态，最大状态差1.1102230246251565e-16。只证明已发生的preconsumer前缀，不代表捕获/接触/连续驻留。报告 `independent_prefix_evaluation.json`，运行原命令、日志、原始CPJ和输入均保留。

之后针对该次保存输入进行独立数学复验：544bootstrap节点/7114bootstrap supports、275当前P、24组global、1088系数与1100端点证书、200连续cell均验过；可信覆盖1s与理想5mm窗口0s分别记录。此复验约57.59s，属于后续模块验证，不拼进第1次实际source时钟；凭证 `source/frame_100/receipt_server_probe.json`。真实凭证转录小检查核201节点、21粗节点、原guard/opportunity入口及修改packet拒绝，通过；无控制求解或plant推进。

## 最早根因修复与第2次实际结果

新增明确offline bounded用途和动态receipt验证回调，旧统计/known/runtime域保持各自拒绝规则；不借旧SHA或将误差归零。复用原完整支持数学，补world坐标系补回舍入外界和整200cell重算。长驻独立读者仅保留已核事件状态，每帧仍核当前全部必要P/证书；重放旧tick拒绝，重启重验前缀。完整验真/编码/落盘时间计入同帧source。诊断仅新生成目标取消计算wall拒绝，生产实现保持原期限，原HPIPM参数和物理门保持。

第2次恢复原视觉KF、approach/native、window/owner/NMPC/actual plant路径；缺图不刷新观测或估计时间。严格模式仍拒绝提前启动。启动前冻结43个本轮代码/配置/生成源/ELF，存于 `frozen_diagnostic_2.zip`（1,834,536B）；该次ELF SHA256=`bf52d2a406010c92182dd270e674e2f6344d317090cfbf326130c5cc91e5e8c1`。

相关验证：9/9 CTest套件通过（Source8、warmup5、receipt guard4及原guard、runner/harness/storage/独立reader）；真实saved-receipt字段名不一致先复现失败，改为最终forecast schema后模块检查通过，失败收据保留。没有重跑旧193实验或无关全仓回归。

第2次输出目录 `build/contact_observed_static_20261028/diagnostic_2`。运行墙钟420.231363327s，退出1，proof worker正常退出0、没有强制终止。115帧本次观测、114条 `NATIVE_POSITION` 诊断命令、5700个1ms实际物理步，model_time=1005.7；原状态仅 WAIT→DESCEND，未到终端任务入口。14帧（tick100..113）完整来源经同次独立读者验证；tick114止于原端点门，未生成world publication或receipt。事件和请求/结果文件交叉核终端窗口/NMPC请求为0；不能把native接近控制计成终端链通过。

| 验收字段 | 第2次实际值 |
| --- | --- |
| offline_static_diagnostic_complete | true |
| offline_static_functional_pass | false |
| strict_timing_run_complete | false |
| static_realtime_gate_pass | null / NOT_RUN |
| capture_pass / first_contact_window_pass / continuous_dwell_pass | false / false / false（NOT_REACHED） |
| diagnostic_command_applied_count / qualified_command_adopted_count | 114 / 0 |
| first_blocker | GLOBAL_ENDPOINT_NOT_TIGHT |
| full_offline_goal_pass | false |

完整source共115次，mean3594.377131ms/P95 27187.635848ms/P99 28137.600311ms/max58922.389462ms，超50ms15次；包含初始化、14次成功验真及失败帧，没有剔除慢样本。whole共115次，mean3646.079427ms/P95 27247.620556ms/P99 28196.765885ms/max58979.940948ms，超50ms115次。分位数使用独立读者的线性插值定义；另一只读失败报告同时给出nearest-rank，不能混用定义。NMPC请求0，mean/P95/P99/max与deadline miss率均N/A；不能称其期限通过。所有诊断计算期间model_time暂停，生产期限和原数值/物理门未改，以上墙钟不授严格时序资格。

独立物理读者重建114次实际采用与previous/cache历史，对5700步逐步重算，最大状态差5.655198531684391e-16；115个body观测输入均由同次实际状态和cache得到。报告 `independent_precontact_evaluation.json`，范围仅PRECONTACT_ACTUAL_COMMAND_PREFIX_ONLY，不授终端/接触资格；最终带NMPC请求交叉核的报告见 `independent_precontact_final.json`。

### 实际首败与有界停止

tick114的轴4（roll）、group1（τ=0、derivative=0、sign=+1），89个full-P上界证明与strict lower witness均有效，但 U=0.0012697226616478412、L=0.001269721402822847，精确间隙5805305625/4611686018427387904=1.2588249941134638e-9，超过原1e-9门25.88%。最坏leaf8为global model105/key[0,4,0,24]、owner8 local2、revision13、107 samples。275个当前P/spec/revision与封口source.cpj逐字段相同；输入/证书没有截断。下界POINT对原P加box的270行精确可行，最小slack1.3900633204764534e-10。失败核验见 `source_failure_independent.json`。

复核原路径的HPIPM成功和保守合法证书不能保证最终全局U−L≤1e-9。当前upper已经过原purification/row-cone，lower使用当前严格可行primal；未发现版本、route、参考或漏用既有证据的接线错误。world坐标舍入适配尚未执行，不能归咎于该接口。要强行使本帧过门，需要更强证据/点生成、求解配置或重试策略，或放宽原门；这些均不属于本次最小接口修复，因此不开展新LP/算法搜索，不消耗最后一次完整任务。此失败不证明真实物理着陆不可能，也不证明最优LP的真实间隙。

功能任务已用2/3、严格0/1；旧性能候选已用1/2、剩余1不变。下一步仅能在有具体、可准入的数值机制或已复现的确定性实现缺陷后恢复；功能通过后仍须完成连续100ms全程证明和同版本实际strict。当前Goal未成功，最终研究资格保持false。


## 交付复核与证据索引

[证据索引](OBSERVATION_DRIVEN_STATIC_EVIDENCE_INDEX.json)保存实际命令、冻结身份、全部必要轨迹/时钟、失败核验与独立读者的路径和SHA256。最终precontact读者11项测试通过，NMPC从事件及请求/结果文件交叉核为0；未运行终端阶段的验收保持未达到。

交付审查发现原runner将诊断的static_realtime_gate_pass保守写为false，与strict未运行含义不一致。原两次run_summary不改写；本报告/独立读者/交付索引采用null / NOT_RUN。当前runner已修正该汇总语义，先以小夹具复现False与None不一致，再6项runner测试全部通过；红/绿日志保留。该改动仅影响报告，不重跑完整任务、不改变原失败或资格。审查其余已读来源边界、诊断隔离和失败采用路径未发现可确认的高/中严重度缺陷；未达到的终端/接触/strict行为未获得审查验收。
