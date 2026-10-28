# 观测驱动 STATIC Goal：资源预检

## 更新：授权清理后可继续（2026-10-28）

用户已明确授权删除下载目录的 Anaconda、ChatGPT、飞书、WPS 四个安装包及桌面 Windows Isaac Sim 5.1.0 目录。已删除并核对目标全部不存在，实测释放17,971,318,784字节（16.74GiB）；之前可再生成缓存清理约1.23GiB。没有删除或移动旧实验/项目证据。收据保存在 `build/storage_cleanup_20261028/approved_deletion_receipt.json` 和 `cache_receipt.json`。

复查按现有无损流式日志布局采用12GiB经验规划，并强制持久输出8GiB、验证暂存2GiB、可用余量2GiB的提前停止门；不把该估算当严格最坏压缩保证。原50GiB建议来自重复展开请求JSON的布局，保留下文作为首次阻塞历史，不再作为当前硬门。参考既有3005帧完整wire348,974,852字节、decoded606,234,636字节，以及四次actual-period任务2GB规划；本轮另留完整来源/失败/构建余量。

本次写入/fsync/readback预检PASS，全部新输出和TMPDIR固定在 `/home/j/ws_aruco_landing/build/contact_observed_static_20261028`。预检可用18,892,931,072字节（17.60GiB）；根分区仅25,387,008字节，不能承载新构建/临时文件。8小时开始 `2026-10-28T15:47:15.145692+00:00`，截止 `2026-10-28T23:47:15.145692+00:00`；身份及预算在该目录 `preflight.json`。预检时功能0/3、严格0/1，未授功能/时序资格。后续实际次数与停止状态见[本轮诊断](OBSERVATION_DRIVEN_STATIC_DIAGNOSTIC.md)。接线与验证见[执行合同](../plans/OBSERVATION_DRIVEN_STATIC_EXECUTION.md)。

## 首次阻塞历史

日期：2026-10-28（Asia/Shanghai）。结论：**BLOCKED_STORAGE**。这是本 Goal 首次资源阻塞记录，Goal 尚未完成；未调用暂停或完成。未启动计算，工作预算未开始，功能任务0/3、严格任务0/1。

## 当前身份与授权

- checkout：`/home/j/ws_aruco_landing`；branch：`feature/predictive-landing-window`。
- 起点HEAD：`bab6dbb95546d6cec0108e232dea0f9b84f342a8`。
- 本次输入：用户采用的 `goal-objective.md`，附件ID `92f9c948-5367-4ae8-90cb-065f5e563bd3`；内容目标为原约5m/30s观测驱动STATIC功能通过后，同版本实跑严格时序一次。
- 旧性能算法已用1/2、剩余1；接线、因果仿真传感器适配与test-only零计算时延诊断已获授权，不等待第二算法准入。
- 保留原六份dirty入口文档、working-set未跟踪原型/文档/结果、CSV与全部失败。仅在原文前增加当前入口，未覆盖旧内容。staged在本次操作前为空。

## 只读实测

命令：`git branch --show-current`、`git rev-parse HEAD`、`git status --short`、`df -hT`、`df -B1 --output=target,avail /home/j/ws_aruco_landing /tmp /dev/shm`、`findmnt`、定点`du -sB1`及`stat`。检查进程时未找到实际运行中的terminal_nmpc/STATIC诊断/offline任务；只命中检查命令自身。未据旧锁文件重启任务。

| 写入位置 | 最后一次实测可用字节 | 结论 |
| --- | ---: | --- |
| /home（仓库/build/证据） | 69,734,400 | 约66.5 MiB，不足 |
| /（含/tmp、/var/tmp） | 30,052,352 | 约28.7 MiB，不足 |
| /dev/shm | 113,741,824 | 约108.5 MiB，且非持久 |
| /run/user/1000 | 约173 MiB | 非持久，不足 |
| /run | 约1.6 GiB | 根目录非用户可写，且非持久 |

没有其他已挂载的持久数据盘；/mnt及/media/j无可用数据挂载。EFI约59MB不作数据存储。空间随其他程序活动变动，首次/home约75MB，后续约70MB；恢复前必须重新测量。

| 已有产物（只读测量） | 占用字节 |
| --- | ---: |
| /var/tmp/aruco_offline_package_build_20261025（三包隔离构建） | 478,580,736 |
| /var/tmp/aruco_owned_source_20261024/development | 53,424,128 |
| build/terminal_nmpc_full_duration_20261011/standalone（含旧证据） | 65,335,296 |
| build/terminal_nmpc_full_duration_20261011/full_duration/SYN_STATIC | 40,022,016 |
| 同任务request_11/result.json，已见最大请求记录 | 14,321,743 |

SYN_STATIC/episode.json仅1s、20请求，不能当30s轨迹或本Goal通过。按相同平均记录体量外推30s×4次约4.80GB（4.47GiB）。若按已见最大请求体量预留601请求×4次，则约34.43GB（32.06GiB）。另须保留一次隔离构建、完整来源证明、输入身份/失败及必要日志。旧源码依赖acados、generated模型与ownership构建目录存在，但本次未重新执行兼容性验证，旧ELF不等于新交付构建。

**规划预留：建议可写持久目录至少50GiB空闲。** 10GiB仅是按平均体量加余量的规划下限，不是安全的最大估计。50GiB是已见高水位外推加构建/证据余量，仍不是尚未实现的新闭环的严格最坏占用上界；不能保证压缩率。现有流式无损记录可复用，选定入口后须再核每帧最大必要输出及运行空间预算。当前几十MiB即使只做构建也不够，不依赖未证实压缩节省启动计算。

## 本次结果字段

| 字段 | 本次值 |
| --- | --- |
| offline_static_diagnostic_complete | false |
| offline_static_functional_pass | null / NOT_RUN |
| strict_timing_run_complete | false |
| static_realtime_gate_pass | null / NOT_RUN |
| capture_pass | null / NOT_RUN |
| first_contact_window_pass | null / NOT_RUN |
| continuous_dwell_pass | null / NOT_RUN |
| source/NMPC/整链时钟及miss数 | null / NOT_RUN |
| diagnostic_command_applied_count | null / NOT_RUN |
| qualified_command_adopted_count | null / NOT_RUN |
| first_blocker | BLOCKED_STORAGE |
| full_offline_goal_pass | false |

未运行的计数不填0；0/3和0/1仅表示本Goal任务尝试次数。未构建/测试/调用source、NMPC或plant；没有计算慢帧、采用或接触数据可报告。既有失败与条件证书保持原结论，不借其授予本Goal资格。

## 恢复条件与剩余工作

用户提供本机可写持久目录（建议50GiB空闲），或自行释放空间后重做预检；本次未删除、移动旧证据，未修改分区/挂载/系统配置。空间通过后登记8小时开始时间，按NEXT顶部先完成最小接线并实际启动STATIC。实现前补必要双时钟/输入域/接口与构建说明；功能最多3次，成功后严格时序1次。完整实时、捕获、接触与连续性门保持，缺证明保持UNRESOLVED；完整离线研究目标保持未完成。

本次仅文档入口与预检收据，按小范围内容/链接/原文保留检查验证；不执行无关全仓回归。文档检查不能算主线功能进展或Goal成功。
