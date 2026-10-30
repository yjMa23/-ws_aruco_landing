# 观测驱动 STATIC 第4次完整功能任务：148帧数值失败

唯一新增的第4次任务已实际运行，并在模型时间1007.4（原初态后7.4秒）因 `GLOBAL_ENDPOINT_NOT_TIGHT` 自然停止。114和131在本次新轨迹中均通过独立数学核验；后续148失败仍使本次完整功能失败。尚未进入终端NMPC、捕获或接触，实际strict未准入，阶段Goal未完成。

原始失败前缀与自动独立reader均已自然封口。独立reader exit0、版本不变、无强停或预算/存储停止，结果确认完整功能false；总入口exit1正确反映功能失败，不能用raw GTest exit0授予功能资格。

## 授权、版本与实际执行

- 按用户明确授权，原run root的持久容量上限改为12GiB，新6小时从UTC2026-10-30 22:58:01.501745至2026-10-31 04:58:01.501745；2GiB scratch、2GiB磁盘余量及全部验收门保持。功能失败即停止，不因尚有时间继续试验。
- 原账本 `build/contact_observed_static_20261028/attempts.jsonl` 保留前三行，原字节SHA256为 `03e563817d841ae92c0a7c8cede9151d787db6a92205df72d999df5f613065a7`。第4次于UTC23:05:21.701142登记，现4/4；未启动第5次。
- 实际case：`build/contact_observed_static_20261028/diagnostic_4`。运行入口 `run_static.py --mode diagnostic`，原约5m初态、STATIC development种子1100000001、观测丢帧及30秒模型预算保持。完整命令见该case的 `command.json`。
- 主ELF SHA256 `f833a23c94c9ca599b2fa0ea3cacb85ecf7dea8315953b0f4f0b1c52ec370c65`；4543运行成员冻结摘要 `5995fe71e6212da7ac4e7a913ee8d5d4b0e3917de0d0a916d66af09fe7f44579`；准入manifest SHA256 `5824ca450fa9a4629db7562f25cf11baf669cfdc6f781a4c1a29ecfebb242467`。本次运行期间控制、数值、评价与依赖保持冻结。
- 原始process从UTC23:05:21.827699至23:23:23.239051自然结束，mission exit0、proof worker exit0、没有强停或资源停止，`frozen_version_unchanged=true`。GTest记录1080.509秒；测试验证诊断退出合同，不代表完整功能PASS。

## 新证据与最早阻塞

实际149次Source请求覆盖0—148，37个ready窗口独立verified至147；114与131的回执已另保存在本次授权目录 `fourth_source_114_131_live_milestones.json`。这证明局部修复在新闭环中越过旧失败点；[原0—131修复及局部证据](OBSERVED_STATIC_SOURCE_PREFIX_REPAIR.md)与全部原FAIL仍保留。

最早且唯一 `failed=true` 的请求是148，其 `ready=false`、`adoptable=false`、`source_registered=false`、`source_gate_pass=false`，没有施加失败请求的命令。现存CPJ中的axis5（pitch）/group1、ordinal1、τ=0、derivative0、sign+查询具有：

| 项目 | 实际值 |
| --- | --- |
| global leaf/model | leaf1，model187，key `[0,5,0,10]` |
| revision / samples | 4 / 130 |
| owner / local | 10 / 0 |
| 上界 U | 0.0021127926019955047 |
| 下界 L | 0.002112791421879414 |
| U−L | 1.1801160907862207e-9 |
| 原验收门 | 1e-9，保持不变 |

axes0—4已完成各4组，axis5/group0已tight，group1触发停止。原始文件为该case `source/frame_148/{axis_5.cpj,source.cpj,input.json,result.json}`，观测与实际状态保存在 `source_frames.jsonl`，实际控制、plant及停止记录未删改。

旧第3次131虽然同为axis5、同名STOP，但其group3/τ0.16/model192，gap约3.509256024658569e-9。旧缺陷已证明是冗余同法向行误入基导致降秩；148只保留数值回退与不足紧度的端点记录，缺中间basis/enter/leave/ratio，不能证明同一实现根因复发。对148的后续诊断仅只读解码保存记录，没有另行执行Source回放、数值重算或修复；本case原定自动独立reader照常完成。独立只读诊断 `acceptance_renewal_20261031_065801/fourth_148_readonly_diagnosis.json` 绑定10个原文件的path/size/SHA，并引用axis映射与原根因证据。

## 资格与未达到部分

| 字段或事实 | 本次实际结果 |
| --- | --- |
| `offline_static_diagnostic_complete` | true，原始前缀与独立reader均已封口 |
| `offline_static_functional_pass` | false |
| `strict_timing_run_complete` | false，NOT_RUN |
| `static_realtime_gate_pass` | null，NOT_RUN |
| 捕获 / 首次接触 / 连续驻留 | 均NOT_REACHED；未取得资格 |
| 诊断施加命令 / qualified adoption | 148 / 0 |
| 计划 / 终端命令 / NMPC请求 | 0 / 0 / 0 |
| NMPC耗时、deadline miss | 未请求，不能填作0耗时或实时通过 |
| 最早阻塞 | tick148，GLOBAL_ENDPOINT_NOT_TIGHT |
| `full_offline_goal_pass` | false |

`consumer_chain_executed=true`仅由实际native命令触发，不能据此声称终端NMPC与接触链路已执行。所有窗口实际计算耗时保留在 `source_timing.jsonl`，诊断的模型暂停例外不授实时资格。旧311-hold、5447段[完整fixture连续证明](OBSERVED_STATIC_CONTINUOUS_DEFECT_FULL_FIXTURE.md)只保留其原固定命令/点初值模型的前置适用范围，不能代替本次未发生的捕获、接触和驻留。

## 独立封口、时钟与证据索引

独立reader从UTC23:23:23.240487至23:41:28.480603，实算1084.977090723秒，exit0。`functional_acceptance.json` SHA256为 `b10138afafdbadfa862655e80e00a92dc0070be66305b0776d2f2adab8052a8c`，case身份 `cbe85f44a3b427bd80bff52973d91de47a3f89ba2bdd92a8f525962cb801e642` 绑定1111个原始成员、803783897B。Source阶段在148失败，upstream阶段确认原任务未完成；capture/nmpc/continuous均NOT_REACHED。physical阶段PASS仅为实际失败前缀的独立物理检查，`first_contact_window_pass=false`，不能写成已接触或着陆。

本次149个请求的完整Source真实耗时（包含预热及失败）为mean7.162060163秒、P95 29.241079780秒、P99 30.499705722秒、max58.282444525秒；38个请求超过原50ms。分位数使用排序后(n−1)q线性插值，原始逐请求数据完整保留。这是诊断的真实耗时事实，不是实际strict结果，也不授实时资格。NMPC未请求，mean/P95/P99/max与deadline miss保持未测；没有用0耗时代表通过。完整runner含独立评价实测2167.151375秒，外层启动/收尾共2173.692516秒，不能混作单次Source时长。

本次授权目录 `acceptance_renewal_20261031_065801/fourth_failure_evidence_index.json` 绑定原始process、最终summary、独立reader、原始case身份、Source逐帧与耗时、148只读诊断及启动封口收据。原三行账本SHA未变，现4/4、strict0，未出现diagnostic_5或strict_1目录。运行代码未在任务期间修改；全部历史FAIL均保留。

## 停止与最窄下一步

按用户第4次完整功能失败即停止的明确授权，不启动第5次，不运行未获准入的strict，不自动修改数值门、HPIPM或求解策略。本case原定独立评价封口及证据交付均已完成，不自动追加计算。

若后续另获局部定位授权，最窄起点是准确复用第4次0—148的观测、状态、实际查询顺序和持久状态，复现上述group1失败，再检查其lower phase与native primal候选，证明新根因及受影响范围。当前未证明可修复的具体新根因，也没有新数学策略获准；本报告不将建议当作已执行或已通过。
