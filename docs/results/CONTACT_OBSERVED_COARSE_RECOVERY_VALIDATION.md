# 观测长失效后的粗恢复与视觉续接验证

2026-10-16，GOAL ACTIVE，完整离线未ACHIEVED。仅test-only ROS-free development功能回归；无一般终端窗口、COMMIT、NMPC或触地，不报告着陆成功。生产核心contact_terminal_candidate.cpp仍为ccd7678…，原三成本144/原失败历史资格不变。理论/I/O/假设/验收和复现分别见[合同](../reference/CONTACT_OBSERVED_COARSE_RECOVERY.md)、[构建](../guides/CONTACT_OBSERVED_COARSE_RECOVERY_BUILD.md)。

## 实现与输入保护

复用原五development视觉输入/c70fab…proof、原config2/noise/dropout/601tick/30s、H≤1、四球、33物理、39/42及50ms。新增的唯一传感器是原GnssSensorModel/noisy YAML：5Hz、.8/1.5m和.1mps Gaussian sigma、100ms延迟、seed1。GT只在独立sensor exporter/评价中使用，controller只读测量；GNSS不提供姿态或终端forecast、不缩小原视觉球。原10.85–10.95s缓存耗尽ABORT数据保持，原source/export/统计artifact/cal/test未写。

视觉失效按原.5s门或合格缓存用尽切至GNSS，沿当前实际body状态/previous/native历史爬升至原NED rendezvous −5m；GNSS z噪声不作精确高度。新合格视觉与GNSS一致后按原.5s混合，达到原.20m高度和.15m水平门后再恢复视觉接近。真实plant状态、native积分与previous不reset；只在重新捕获时按实际测量重建descent参考。粗阶段没有原39连续接触证书，不能把其采样结果外推完整鲁棒/真实执行资格；视觉采用仍经原完整/最大连续前缀Coverage，所有拒绝保留。

原接近harness/冻结baseline源码不改；专用生成器对其确定性插入并保存完整before/after及SHA。原runtime/ROS/GT隔离和所有运行禁令保持。

## 五原任务与最终源码

最终Recovery header SHA `3e415a0b9eb76cc9955cbae075bff553bcc33d05d0a52d3ca6b581781c599bf5`。最终锁住Abort的binary重新实际运行同五输入，四份完整数字文件（steps/native/全部attempts/metrics）逐字节同已从完整恢复副本全量数学重放的原件，3000条非耗时事件逐值同一；新的GNSS/阶段/目标仍逐项独立重算。未把再次执行算成十个独立数据集，也未再次声称执行全部数学。所有新耗时与前轮原耗时分别保留。

| Scene | 实际步 | 视觉采用 | 粗恢复采用 | 恢复/重捕获 | 重捕获后视觉采用 | 最小采样脚间隙(m) | API max(ms) |
|---|---:|---:|---:|---:|---:|---:|---:|
| STATIC | 6192 | 230 | 300 | 2/1 | 137 | 1.307435890 | 13.192227 |
| TRANSLATION | 6192 | 207 | 326 | 2/1 | 46 | 1.001142994 | 11.168509 |
| HEAVE | 6192 | 195 | 340 | 2/1 | 37 | 1.057931256 | 10.976578 |
| ROLLPITCH | 6192 | 209 | 324 | 2/1 | 48 | 1.034588709 | 10.204119 |
| COMBINED | 6192 | 206 | 327 | 2/1 | 45 | 0.976354534 | 11.521826 |

全部30s/600tick、合计30960实际小步、1047视觉采用、1617粗恢复采用、10次粗恢复/5次视觉重捕获，续接后313次视觉实际采用；105 bootstrap和231 immutable合格缓存周期单列。五任务均MISSION_BUDGET，未到.5m TestHeight。原39采样负值0、原42沿途拒绝30960，后者是接触前诊断，不当成功/失败着陆判据；未触地、landing_success=null。完整实际state/u/previous/gap/39/42仍在原JSONL，另有30960行完整轨迹与独立等效点误差/速度/姿态/约束CSV，误差RMS/P95/max、最小39/42及失败原因按场景交付。

独立全量重放209400完整cells、404350严格Decimal cells；五份完整恢复副本均实际写入/fsync/读SHA后读取，不借原actual目录。原完整1s请求共512次path不可行（包括19次invalid），全部full/selected/raw matrices和原因保留；19次为原严格可信覆盖拒绝“full uncertain interval exceeds trusted coverage”，未扩H、加时间epsilon或删除最后源点。较短连续前缀只按原规则采用，不把原full失败改PASS。

## 耗时边界

最终3000决策API周期mean/P95/P99/max=3.091865/9.797037/10.201182/13.192227ms，0次>50ms；全部样本及按QUALIFIED_APPROACH/COARSE_RECOVERY/VISUAL_REACQUIRE/CACHE/bootstrap拆分统计保持，不能靠廉价H0周期隐藏新请求。边界含GNSS消费、forecast映射、native、完整/前缀Coverage及候选/粗诊断输出至决策末；不含此前sensor/estimator/export生成、最终事件末尾/plant/封存，不是完整上游或WCET资格。

## 负例、独立传感器与回归

原GNSS模型两次750行导出字节同；纯Python MT/记录的GCC11 normal stream/ECEF/profile独立重算750行，位置差4.192186e−9m≤预定1e−7、速度差0，采样/100ms释放正确。Gaussian sigma不是有限安全概率界；不外推其它标准库位同。

只给sample≥1005s的GNSS测量增加100s传输延迟的负例保留全部均值/noise/sample和视觉输入。最终binary在1006.5s、131决策周期有限COARSE_GNSS_UNAVAILABLE，未产生粗恢复或终端命令；完整封存/全量恢复/独立重放通过。这是预先固定的负例，不代替五正例的续接验收。

另实际复现同一Recovery对象Abort后新GNSS到来时target仍给输出的接口FAIL；共享target增加非active拒绝，原同输入测试转PASS，不修改GNSS门或中止条件。最初探针自身1001.3 query早于已消费1001.3000000000001的错误时钟FAIL亦保持，改为精确记录stamp后才复现真正接口缺口；未加epsilon。全部原源码/精确输入测试/前后binary/SHA留证。

相关7入口80 GTest与新增Abort 1项通过，更新后的4边界项再次通过；334条native float独立通过。全部530个父src文件SHA不变，新测试未注册入原包CMake，复用当前源码旧33/571 GTest/604 colcon资格，未冒称本轮新colcon或其它包/全部Python复测。

还保留：首次错误validator私有符号的build FAIL、批量模拟GNSS缺少早期到达导致的错误positive unit FAIL（并补同输入late-batch拒绝负例）、辅助double trace误当float ABI的reader FAIL（实际native CSV与原float门保持）、新增target未重新配置的build FAIL、PosixPath序列化/partial state、首个启动器空间守卫和错误相对路径。所有FAIL均按层次记录，不据此覆盖原raw4/strict-gap/timing/inner消融FAIL。

## 复原与范围

RUN build/contact_observed_coarse_recovery_20261016。原五全量数学数据由各scene*_final manifest定位；最终guarded数据须全部base+delta+manifest，不能只复制新小delta。GNSS原件/blackout overlay、全部代码/config/命令/exit/log/SHA与pre-fix binary另入metadata；数据归档及实际恢复凭证按[索引](CONTACT_OBSERVED_COARSE_RECOVERY_EVIDENCE_INDEX.json)。缓存是部分副本，RAM不跨重启。

为容纳这些证据，只对已核索引的本任务历史输出/元数据作完整字面封存、真实恢复、同SHA路径别名，93+320份父元数据、1137个父缓存别名及3+16+4+3+1份历史输出可恢复；另3份本模块快照有完整字面checkpoint。不改原档案/工作树/冻结baseline/FAIL字段。当前九份RAM plan替代旧bootstrap顺序；为避免绝对长symlink另占4KiB，部分使用记录的短RAM链接，helper重建两层路径。历史16文件脚本复用的“Three”stdout字样误计，实际manifest/seen/fsync/SHA和receipt均为16，原log不改。

已完成的是已见development观测下的粗恢复/视觉续接功能，不是未见controller、非对齐compute/adoption delay、粗恢复连续/执行证书、完整上游处理或一般终端窗口/NMPC联接。原位置球仍大于5mm捕获余量；保留空robust捕获及其它负结果，不把仿真校准称真实安全概率。实际命令的first-touch/rebound/finite-settle与公平终端比较仍待完整离线验收。SITL、online、真实动态接触、正式采集、实机禁令保持；未stage/commit/push，GOAL ACTIVE。

追加可复现性实测：按构建中新的空目录/同SHA复制profile manifest配方再次配置、完整构建三个入口；新5边界/Abort检查通过，新GNSS输出字节同原。新binary实际执行完整静态30s，四数字文件/600非耗时事件同已重放冻结原件、coarse模式再次独立核，完整档案实际恢复通过；不计作新的独立controller cohort。证据document_reproduce_verified.json。

封存追加负记录保持：三次新档案空间守卫FAIL、零空间直接包装器两次exit1（首个child stderr未留存，不能推断其确切异常）、一份155648字节partial plan，以及仅接受新/run缓存而误拒父/dev/shm缓存的helper FAIL。最终同字节恢复按父缓存记录路径修正、九份plan均通过；未修改控制/可信时域/50ms门。只有存储事务保留量按显式256KiB预算完成已暂存档案，原2MB预算守卫FAIL不覆盖。
