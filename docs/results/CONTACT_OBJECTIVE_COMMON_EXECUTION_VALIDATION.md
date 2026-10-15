# 当前三目标共同执行与保留的数值、时限失败

2026-10-14。状态 CURRENT_THREE_OBJECTIVE_MATRIX_REPLAYED_WITH_REMAINING_FAILURES。完成的是当前源码下三臂144个explicit known-synthetic接触前有限任务及完整独立数据；GOAL ACTIVE，离线未ACHIEVED，不称着陆成功。见[执行前合同](../reference/CONTACT_OBJECTIVE_COMMON_EXECUTION.md)/[构建](../guides/CONTACT_OBJECTIVE_COMMON_EXECUTION_BUILD.md)。

## 共同输入、实现和实际执行

直接复用现有CommonContactMission及独立reader，没有新增选择器或改控制源码。原三臂完整configure仅改新build/output并打开已验证的结束周期录制；原cold-gap开关保留OFF，不用后来FULL专属ON实验替换原对照。原六场景、八方法、3600源/723600节点、5m实际初态、33物理/native/.05s控制/.005s评价/30s预算、20完整端点、39/42和50ms门不改。运行时三臂均在同一tmpfs写实际case，编译/归档不与控制计时并行。

三generated库54文件各自SHA不变，实际链接FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY对应的不同库已核对；当前419源码文件与执行前快照逐SHA相同，Git HEAD938943a70b11ba569341f5809e6c9a7b82c88e7e/index6301746b7461e84499fdbf2ef23792a2a5f6bf73a114dfa9a0cb6d445737bbbb保持。各35实际对象/780依赖、2binary/10运行库分别记录。输入/基线未按新结果调参，每臂51个冻结baseline的native、实际step和未提交boundary trial文件与旧同臂字节完全相同；三臂所有共同源SHA相同。

|目标库|任务|实际步|终端采用|恢复采用|恢复违规|完整周期超时|完整max ms|
|---|---:|---:|---:|---:|---:|---:|---:|
|FULL|48|175407|360|100|0|5|132.766759|
|TRACKING_ONLY|48|174813|309|98|0|7|191.050414|
|IMPACT_CAPTURE_ONLY|48|176234|414|119|0|2|53.034929|

三个实际入口及三个完整独立reader都退出0，各period recorder实际回归退出0；这些PASS只证明产物和重放一致，**14个完整周期超时仍FAIL**。总526454实际步、1083终端采用、317恢复采用/3056恢复步、10311候选状态；45未提交边界trial、3采用但零物理时长、14生成但未采用控制分别保留。45模型域退出、61接触前恢复退出、14时限退出、24预算到期。正常native149670路径负样本、526059沿途终端拒绝保留，恢复路径违规0；实际足gap保持正，actual_touchdown=false，landing_success/false-safe不可测。

## 重点消融、数值失败和独立误差

TRACKING_ONLY A-ATT：STATIC/TRANS/HEAVE各18次终端采用后恢复；ROLL/COMBINED在完整时限门停止。IMPACT_CAPTURE_ONLY A-PRED同样前三运动各18次采用后恢复、ROLL/COMBINED完整时限停止。两个不可行情景均有限预算到期，不删除。FULL的五个A-CP完整时限FAIL保持；已有另一个cold-gap ON有限实验的0miss不能覆盖本组OFF结果。

1259份独立诊断中1253 raw0、6 raw4；另1083 accepted副本单列，不作为额外求解。六raw4为TRACKING_ONLY、A-ATT、ROLL首tick271的短N6..1请求；N6..2均有原RESET_COLD和追加RESET_BRAKING_COLD失败，N1原单次失败。输入、原first attempt、末态/残差/QP名称空间与累计时间保留，12份请求/result另存RUN/remaining_failures_tracking_only。仅raw4不能推出不可行，尚待同请求可行性或数值修复；不以新的raw4覆盖旧九raw2/其他历史FAIL。当前数据不证明两组消融全域通过。

独立max source2.220446e-16、body point8.881784e-16、native1.788139e-7、plant1.421085e-12、metrics7.275958e-12、reference2.220446e-16，均在原门。每步实际RK4/独立exact、原39/42、cache/reference/owner及全部candidate验证，不调用tested binary/native/solver。显式合成输入不构成新heldout、校准或仿真统计概率，更不是真实安全概率；realH0不变。

## 完整时间与交付文件

50824完整控制周期含实际结束出口与迟到拒绝，同周期max合并不重复计数；mean/P95/P99/max=.307397/.183109/8.529333/191.050414ms，14miss。三臂完整、window、solver、backend各自mean/P95/P99/max/deadline都在独立报告及CSV。完整周期仅原controller/owner/native/深复制/小记录边界，不含预先源生成/大型退出导出/plant及上游观测估计；不是完整观测链耗时或WCET资格。

|合并边界|count|mean ms|P95 ms|P99 ms|max ms|>50ms|
|---|---:|---:|---:|---:|---:|---:|
|完整controller|50824|.307397|.183109|8.529333|191.050414|14|
|window|1280|10.063460|31.517826|50.760009|186.640222|14|
|累计solver API|1259|7.736033|28.326838|50.412601|53.884328|15|
|累计backend|1259|7.249453|27.552954|48.835308|52.801898|10|

3798个规划/求解/后端样本从三个持久archive实际重读提取，按原独立reader顺序复算每臂统计字典逐值相同，完整周期样本亦从原events重新合并核对。子边界miss嵌套于不同调用，不能相加或替代完整周期14miss。

RUN `build/contact_objective_common_execution_20261014`：`metrics_all_144.csv`完整144行实际终点/误差/约束极值/停止分类，`timing_episode_boundaries.csv`各episode四边界，`complete_period_samples.csv`50824原完整样本，`planning_solver_backend_samples.csv`全部规划/求解/后端样本及`timing_all_boundaries.json`合并统计，`matrix.json`独立全量汇总。三个原archive保存完整轨迹、全部误差/39/42、native及solver输入/失败/事件、编译与运行库。

源码未改，本轮按419 source/1263 package依赖及原模块860依赖字节相同证明复用13相关入口、22低层覆盖（18+4环境修正）、33/571/604安全colcon；没有宣称本轮重跑这些旧回归。三个不同OCP由本轮各48实际及全量独立重放资格化。旧启动环境FAIL仍保留。汇总器首次初始化字段名错误、复用检查首次文件名错误、stream TextIOWrapper及统计排列错误的原源码/输出/退出均留档；只修新报告接线，不更改任何实验数据或数学门。

## 持久封存

目录 `/var/tmp/contact_objective_common_execution_evidence_20261014`：

|档案|字节|SHA256|实际逐文件恢复|
|---|---:|---|---:|
|full.tar.xz|240906940|3cc5d2800dc2d3d80bffdb07bfc6fbcec8258b872f9fafeab697b07eb64e7f6c|5722|
|tracking_only.tar.xz|228065500|4f8ae3c1269ead4d1b4b8bdd6fe5b7c5833b6aba30585550536aa10a2a0f34cd|5574|
|impact_capture_only.tar.xz|269454420|73ff958ef00d5e9224f06277a9f1f1b5ef7791ecc936d61a49810ed12d3d6ac4|5934|

每个逻辑文件均实际写入/fsync/重读SHA通过，三个逻辑字节分别1975469310/1834768420/1991769983；本次为逐文件恢复，没有同时保留全量恢复目录。标准tar内无外部成员引用，完整留存解包见构建说明。最终命令/配置/exit/log、源码、所有修正前报告/FAIL、CSV及文档另行metadata封存核验后记录receipt，不以data archive PASS代替数值或阶段通过。

空间不足时先核不可变原archive SHA，逐成员实际写入/fsync/重读并核对应task-owned副本相等，才回收4680308680字节旧三臂输出重复副本；原f1215ed3...归档及全部失败持久字节未动。另按已验证新原档案逐SHA回收2244105242字节旧模块RAM副本（含已持久保留partial），各清单记录路径/字节/SHA。新已封存case可回收自身RAM副本；不改源码、冻结输入或旧归档。更广观测闭环、剩余时限/数值、公平physical first-touch及真实资格仍未验收，SITL/在线/动态真实接触/正式采集/实机禁令保持，GOAL ACTIVE。
