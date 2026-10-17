# 相邻参考与零预留分支：共同执行阶段记录

2026-10-16，GOAL ACTIVE，完整离线未 ACHIEVED。当前源码 `contact_terminal_candidate.cpp` SHA `ccd767877babb645720b46a8c08c709d0dd64ab0467e05fcf7a5255ac64c3d7a`。仅离线；未触地，不报告着陆成功。理论、I/O和验收分别见[共同执行合同](../reference/CONTACT_REFERENCE_TRANSPORT_COMMON.md)、[零预留作用域](../reference/CONTACT_COLD_SEED_FLOOR_SCOPE.md)及[构建](../guides/CONTACT_COLD_SEED_FLOOR_SCOPE_BUILD.md)。本文件记录已执行的范围，未执行工作仍在 NEXT_DEVELOPMENT_PLAN。

## 原正常三成本的实际失败

源码 `0470862…` 下三成本各48任务均已实际执行、独立检查执行迹线并持久封存/逐成员实际恢复。C++进程退出0没有被当作控制验收通过：

| 成本 | 最终 raw0 / raw4 | 完整控制周期 | 50ms超时 | 最大周期 |
|---|---:|---:|---:|---:|
| FULL | 480 / 8 | 17037 | 1 | 80.250574ms |
| TRACKING_ONLY | 480 / 8 | 17037 | 1 | 59.843449ms |
| IMPACT_CAPTURE_ONLY | 500 / 0 | 17063 | 0 | 43.651668ms |

前两成本均在 scene2 HEAVE、tick272..275 的原8请求失败，最后一个周期两次调用累加超时。原 raw4、发散矩阵、实际 previous、原有序请求和没有成功私有 donor 的事实均保留。原稠密读者两次 FAIL 也保留；没有放宽读者比较预算。IMPACT 有一次中间 raw4 后由原既有 refinement 完成，不能写成所有 attempt 均 raw0。

冷种子原本在该升沉分支返回零附加预留；全局正 floor 将其改为正值，触发原 `old>0` 增量外推，前7个请求产生超过原10mm上界的内部终端 lower。第8个请求不能据 raw4 推断物理不可行。共享修正只让原 cold seed 已启用的脚追加原1e-7 floor；原 advance、外推公式、搜索预算、物理/误差、39/42、KKT、严格 raw gap 和50ms均未改变。

## 原失败输入及原历史的定点资格

专用测试先实际复现原16个失败，再仅在目标调用启用作用域修正。72次实际 request 字节相同；56条重复原失败前缀的全部非耗时迭代、lower、参数及矩阵逐项相同，原前缀私有 donor 为空由原事件与实际输出共同证明。16目标全部 raw0/Bound，完整API最大32.857869ms；这不是再次机会搜索或换输入。

独立重算 cold seed、首 attempt lower、原约束/轨迹及连续 coverage：FULL/TRACKING 各1320区间，合计2640；稠密4N事件66/56，最大矩阵误差分别1.137e-13/4.264e-14。所有原失败矩阵仍在完整字面档案中。测试开关只用于原历史重建，不进入下面普通任务构建。

## 首个普通 FULL 48任务记录

新空构建明确不含 `CONTACT_ADJACENT_RESERVATION_TEST_CONTROL`，实际二进制、53编译源、40对象和动态库路径均留证。48任务、3600共同source和原51 baseline输出已核验；baseline原文件不变。500次候选全部 raw0/Bound，881个 attempt 全部 raw0。结果为15 PRECONTACT_MODEL_LIMIT、25 RECOVERED_NO_TOUCHDOWN、8 BUDGET_EXPIRED，无触地。

17059个完整控制函数周期 mean 0.298660ms、P95 0.194503ms、P99 9.173307ms、max 32.545018ms，0次超过50ms。全部样本在 `scoped_floor/full_period_samples.json`；窗口、solver、backend、导出耗时和逐任务误差/约束分布分别在 audit/physical 原记录。此边界不含上游观测估计预测、plant或导出，不是WCET资格。

独立实际执行迹线完整性通过：176712步、450次终端采用；450份采用 witness 的4275名义节点重新积分和实际 lower 检查通过。最大增广RK4闭合误差4.012e-11；path/terminal减lower最小值为−1.067e-12/−1.605e-10，保持原独立比较预算1e-8，没有据此修改严格 raw gap。稠密/标量保存读者通过，30稠密4N事件最大误差2.843e-14；不声称所有 witness 的独立KKT及连续coverage已证明。

独立迹线完整性不等于所有执行点满足全部终端约束：全任务原记录仍有49890个 path_violating_samples 和176571个 terminal_rejecting_samples，含基线、前接近和不可行场景，逐方法/场景数据原样交付，不改计数或称零违规。本小节为首组完成时的记录；随后两组及原历史/121/包结果见下节，不能混用不同源码数据。

## 数据、失败与恢复

RUN `build/contact_reference_transport_common_20261015`；当前普通任务子目录为 `scoped_floor`。原三成本数据分别由原共同矩阵 archive + 本轮 delta + logical manifest 恢复；IMPACT可复用相邻预留 archive 的同字节成员。当前 FULL 数据为784714282逻辑字节/7022成员，需要索引列出的全部 prior archives、新 delta 和 manifest，已逐成员实际写入/fsync/重读SHA，非同时全量展开。

原历史前后四套测试完整字面档案 `floor_scope_runtime.tar.xz` 为10267840字节，SHA `b5a8353aa08a451003937099d790c248a18fbe091bb6ed2b2a437a91c9d79c97`，1256文件/96链接全部实际恢复。当前 FULL delta 10221300字节，SHA `6dfa3ba6fffded8bf2e1af4527728785b819a3931fa48f797dd403faf1a465ed`。新档案采用标准 tar.xz preset9，仅压缩表示变化，逐文件字节核验保持。

自身重复诊断/对象/成功轨迹副本只在完整封存及实际恢复后回收；原16个正常矩阵 raw4 输出与请求仍在活缓存，所有前后测试 FAIL 字节在字面档案。baseline别名与source硬链接均先核同字节，完整缓存恢复必须按[证据索引](CONTACT_REFERENCE_TRANSPORT_COMMON_EVIDENCE_INDEX.json)，不能假设 RAM 目录完整。旧16份完整恢复诊断因空间移至 `/dev/shm` 的同字节缓存并保持原路径别名，原持久档案不变。

错误工具记录保留：两次空间选择守卫 FAIL、回收脚本误用 pass/pass_ 字段的 FAIL，以及独立名义读者在 physical 输出产生前提前启动的 FileNotFoundError。前者在任何回收前停止；后者按依赖顺序、同一已有实际数据重读后通过，没有重跑控制器覆盖失败。

scene标签勘误：源码 scene2=HEAVE、scene3=ROLLPITCH。旧原scene3 N2目标曾误称HEAVE；当前文字已纠正，全部输入、原封存文本与SHA不变。旧 inner 约束消融、共同约束三成本口径及所有旧 FAIL 均保持。已复核父24个档案SHA；未stage/commit/push，原sole staged与受保护dirty文件SHA不变。

供查看的29.8秒视频来自此前已核验的 IMPACT/A-PRED/COMBINED 执行日志，是几何回放；结果 RECOVERED_NO_TOUCHDOWN、最小间隙2.629532mm，不代表本次新源码完整矩阵已通过，更非SITL或实机录像。视频SHA `8f137fea2455c91357cd1918aa52ecba661e1a53b25d7a875122cf158c2e4980`，本次再次完整解码退出0。

长视觉失效粗恢复/连续续接、未见controller、非对齐时延/上游完整耗时、实际命令 first-touch/rebound/finite-settle，以及完整三成本公平对照仍未离线验收。仿真校准不称真实安全概率，全部运行禁令与GT边界不变。

## 同一当前源码三成本144任务与原历史回归

2026-10-16续验：FULL、TRACKING_ONLY、IMPACT_CAPTURE_ONLY均在当前ccd7678源码、普通无test-control宏、相同原约束和三固定成本库下完成48任务、实际执行独立重放及持久数据恢复。三组3600source逐字节同；各51份冻结baseline输出分别实际读回同原文件。

| 成本 | 完整周期数 | mean / P95 / P99 / max（ms） | 超50ms | 最终候选 |
|---|---:|---|---:|---:|
| FULL | 17059 | 0.298660 / 0.194503 / 9.173307 / 32.545018 | 0 | 500 Bound |
| TRACKING_ONLY | 17059 | 0.277846 / 0.197175 / 8.830982 / 24.445113 | 0 | 500 Bound |
| IMPACT_CAPTURE_ONLY | 17063 | 0.302555 / 0.201558 / 7.577803 / 43.326730 | 0 | 500 Bound |

合计530180实际步、1350终端采用、51181控制函数周期，mean/P95/P99/max为0.293021/0.198676/8.529939/43.326730ms，0超时；2527个raw0 attempt与1个中间raw4均完整保留。结果45 PRECONTACT_MODEL_LIMIT、75 RECOVERED_NO_TOUCHDOWN、24 BUDGET_EXPIRED，无触地。149670个全轨迹path拒绝样本、529698个terminal拒绝样本按原方法/场景/阶段计数，不能写成全域零违规；恢复path违规计数0只归对应已见恢复段。

三组采用witness共12825名义节点独立重算原lower/动力学；2850份诊断/采用导出保存scope中，95次完整稠密4N与16064次标量事件分开审计，最大稠密误差1.137e-13。不外推全部witness独立KKT/连续coverage。144行逐任务误差/约束/失败/耗时指标在 `scoped_floor/metrics_all_144.csv`；58284条完整分边界耗时在标准XZ压缩CSV `timing_samples_all_144.csv.xz`，已解压逐条（含重复项）对原样本验证：51181 controller、1575 window、1500 solver、1500 backend sum、2528 backend attempt。未包含上游、plant或导出，不是WCET。

当前源码再次执行原四ROLLPITCH/COMBINED失败目标与原IMPACT tick271/272私有历史，共61次原调用。383份JSON除四类数字耗时之外全部literal bytes同父final_cohort，原request/previous/私有donor不变；四目标完整API为1.129522/2.744732/1.043893/8.009957ms，IMPACT原tick271/272为46.258964/21.940211ms。独立7470连续区间、89完整4N与194标量事件通过；两份原负gap末态继续严格拒绝。原52.464244ms旧策略FAIL不改。

普通无宏原121队列实际/独立通过，117 Bound、4原必要排除、无新增数值失败；原inner消融20 FAIL与当前共同约束对照分开。当前源码隔离C++包33目标/571 GTest及colcon604项0 error/failure/skip；其它包/所有Python CTest未复测。capture/period/search三个相关CTest通过。

九恢复首轮已逐既有GTest实际执行并独立重放，但启动器未显式固定OMP/OPENBLAS，与构建合同不一致，故保留该轮，另在相同binary/输入/原参数、OMP/OPENBLAS各1下完成九项一致环境资格。每项均完整真实恢复、对原实际文件逐字节比较，再独立重放；9组合无缺项。合计29326步、247终端采用、85 dispatch/receipt、81恢复采用及13恢复确认，2827周期mean/P95/P99/max为0.917487/7.064737/20.424379/34.562170ms，0超50ms；恢复path与固定Tc违规0，90个前接近path拒绝样本保留。原steps/native/request与父完整档案同字节。原第8项执行成功后的封存空间守卫FAIL和整批exit1保留；通过已验证元数据/源码副本的同字节别名释放空间，再从原已完成staging数据继续封存/重放，第8项控制器没有重跑，第9项仅按原输入运行。

## 完整字节档案与缓存续接

原61调用924成员完整数据采用已预先约定的可逆数字耗时表示：195份成员直接引用父完整字节，188份只另存四类耗时的原数字字符串，其余文件为字面tar.xz成员；新delta仅895244字节。所有924成员均已同时真实恢复、逐文件fsync/重读SHA并与原实际输出完整bytes比较，恢复后的三数学读者再次通过。矩阵、失败字段、负零和所有新耗时均未丢弃或浮点重打印。还原工具为RUN `restore_clock_archive.py`，需要对应logical manifest、base和delta三者；不能只复制delta。

本轮元数据已有 `progress_metadata.tar.xz`、`runtime_metadata_checkpoint.tar.xz` 与 `qualified_metadata_checkpoint.tar.xz` 三个完整字面检查点；实际恢复通过后才将自身重复源码/元数据/FAIL缓存迁为同SHA路径别名。源码工作树、冻结baseline及原档案不动。重启时先从最终metadata字面增量提取工具和cache plans，依次按RUN `qualified_metadata_cache_alias_plan.json`、`runtime_metadata_cache_alias_plan.json` 恢复运行元数据，再恢复 `checkpointed_source_cache_alias_plan.json`、`metadata_checkpoint_cache_alias_plan.json`、`adjacent_metadata_cache_alias_plan.json`、`original_failure_cache_relocation_plan.json`；统一工具 `restore_exact_cache_plan.py PLAN` 会核archive、成员和原路径SHA。它只恢复缓存，不执行控制器。原源码快照是检查点时刻的历史，不以其旧文档文字覆盖当前事实源。


一致线程环境恢复九项结果在 `scoped_floor/recovery_nine_aggregate.json`，逐项原始周期与窗口耗时在各 `recovery_fixed_threads_m*_period_samples.json`；全部稠密结果、采用/receipt/actual previous、状态/native/错误分类可由各logical manifest及父 `related_complete_runtime.tar.xz` 和新delta恢复。首轮九项同样全部保留，不能与一致环境九项混算成18个独立统计测试。原空间守卫FAIL、明确拒绝非法读者组合的预期exit1及批次exit1均不覆盖。

当前普通原121队列完整API最大23.013039ms，117 Bound/4必要排除；恢复后的同一121实际输出再次独立重放通过。当前包932逻辑成员亦全部真实恢复、逐文件完整bytes比较；不以相同源/旧包检查代替本次新空构建和测试。


## 冻结原历史下的完整确认周期

进一步核验发现：普通新矩阵tick271/272虽然request同冻结原件，前缀迭代并非原私有历史；初次跨上下文比较FAIL保留，不能把普通矩阵时间当作原donor资格。隔离 `contact_original_confirmation_offline` 复用原common完整控制器/唯一plant，只有生成harness内的测试策略调度：旧前缀、当前target；生产源码和normal harness文件SHA不变，未注入状态或previous，未改任何门限/搜索机会。

该实际3079步任务的原tick271/272请求分别为原07b594…/2fe745…，完整非耗时诊断（含primal/dual/lower/参数/所有矩阵）与原输入专项逐字节同，末次完整迭代等于原私有witness。原W档案成功前缀的全部留存非耗时字段亦核同，原省略成功矩阵不冒充原已保存矩阵。tick271仍为WAIT确认，tick272真实进入COMMIT、所选Tc=1014.55、1次原机会；未用再次搜索或恢复退出替代修复。

**原完整controller确认周期** tick271=46.938703ms、tick272=21.872785ms，全部297周期0超50ms；这是原失败输入/previous/私有历史下的完整窗口/owner周期，非单候选API。上游观测估计预测仍未包含。18次实际终端采用，最终RECOVERED_NO_TOUCHDOWN；600共同source/120600点及完整执行独立重放通过，18采用witness/171名义节点及实际lower通过，219完整稠密4N事件最大误差1.137e-13。

1090逻辑成员全部真实写出/fsync/重读SHA，并与原实际文件完整bytes比较。恢复后的独立读者使用仅指向恢复cases及恢复参数文件的只读上下文view，再次重放输出与首次完全同。delta 6289100字节，需要父IMPACT archive和logical manifest共同恢复。原跨上下文比较FAIL、housekeeping适配器缺少__file__的失败、未落盘的补丁校验失败均保留为工具层记录，不改原实验数据。


## 当前源码执行视频

最新29.8秒720p视频为 `build/contact_reference_transport_common_20261015/video/current_offline_replay.mp4`，SHA `aa9aa3502ffd65577fe6d341ced21864d15f989cdf92d107f5d127b6e781bc46`。输入是本次ccd7678普通无测试宏IMPACT/A-PRED/COMBINED任务的五份原执行文件，均从当前逻辑档案实际恢复并逐字节核SHA。3079实际步、18终端采用、5恢复采用；最小离板间隙8.711139mm、最终55.375895mm，RECOVERED_NO_TOUCHDOWN。视频逐帧使用已完成日志状态、不插值，几何重算脚点最大误差4.441e-15m，596帧完整解码退出0，终端/结束画面已检查。前段按实际时间播放，末段0.125倍慢放；未启动新控制任务或SITL。

初次复用渲染器误保留旧2.63mm结束字幕，QA发现后改为从本次saved_gaps自动取值。错误视频/脚本/解码记录全部在video_initial_summary_label.tar.xz封存且逐文件实际恢复；原路径维持同字节缓存别名。新旧视频不能混用。为容纳新证据，将父相邻预留RUN剩余319份已封存自身元数据/旧视频副本从原完整archive实际恢复、fsync/重读SHA后改为同字节别名；工作树、原FAIL和持久档案不变。对应额外两份缓存计划为remaining_adjacent_metadata_cache_alias_plan.json与video_initial_summary_label_cache_alias_plan.json，按当前索引恢复。

最终module_metadata.tar.xz只储存本轮新增或变化的完整字面元数据；完全相同的历史成员按module_metadata_payload_manifest.json引用上述三个完整检查点。恢复需要全部被引用档案，不能只解开一个增量。工具及全部cache plans作为新档案字面成员保留，便于重启后先恢复缓存。工作树源码快照按qualified_source_manifest及其逐级前身重建；证据索引自身与写索引命令输出单独保存，避免自引用。
