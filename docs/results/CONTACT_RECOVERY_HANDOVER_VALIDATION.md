# 连续恢复切换与重新规划离线验证

2026-10-12；RUN `build/contact_recovery_handover_20261011`（前一日建立）。结论 **CONTINUOUS_RECOVERY_VERIFIED_RECOMMIT_RETAINED_FAIL**，完整恢复→重新COMMIT链 **未通过**，GOAL未完成。理论与编码前构建见[合同](../reference/CONTACT_RECOVERY_HANDOVER.md)和[指南§22](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md#22-连续离线恢复空窗原生恢复及再规划编码前)。

## 已实现和实际结果

新增仅test/contact_recovery_offline三个文件，复用原task/owner/guard/binder/solver/plant/native/central point；没有production接入或冻结baseline/solver参数修改。原STATIC初态、cycle0..4候选和OOD输入保留；故障checkpoint对旧报告最大差7.744e-15，预算1e-10。原1000.2 OOD失败没有命令/证据/直接plant推进，撤销terminal资格并更新generation。只有独立执行器在1000.2→1000.22重放1000.15已实际采用terminal u，采用时间不刷新。

POSITION请求1000.202、独立反馈sample1000.209/receive1000.21、native首次实际采用1000.22分别记录；反馈确认时task仍RECOVER。20ms空窗COM下移0.745323mm、vz增加0.000180108m/s，旧控制到首次native采用年龄70ms。空窗path39最小0.114599、几何数值下界0.0226718；**撤销terminal资格后的旧命令仍物理生效**，这一假设由用户单独授权，真实PX4切换与保持未测。

首native恢复控制ΔT=+1.019560N，Δrate=[-5.67348e-5,-1.134706e-4,6.71484e-12]rad/s，原3N/.15rad/s门通过；独立desired-reference跳变3.0558144e-5rad，通过原synthetic .25rad门。native使用B点测量，central COM→B含杆臂速度/向心加速度；actual q始终plant值，desired q分开。native推力29.43N/normalized与owner30映射分别保留。默认native参数和零采用延迟是假设，没有真实执行残差资格。

持续RECOVER并tick原watchdog；1000.9实际COM已上升51.867722mm且vz向上、路径通过，1000.949显式ack返回WAIT；原0.8s恢复、0.5s WAIT、1002 mission预算未变。之后新generation基于实际状态/native previous/reference重新规划固定T=1001.95。

10次重规划（1000.95…1001.4）均backend raw0、VALIDATED_CANDIDATE，但完整robust coverage均拒绝，诊断candidate继续为null、没有新terminal命令或假ACCEPTED/feedback。原task attempt status=4，path lower从-0.000333到-0.000667，terminal lower从-0.134627到-0.057918（原API原因仅保留六位报告精度）。1001.45按原WAIT预算进入RECOVER，失败tick无advance。未成功重新COMMIT的新增验收EXPECT_GT(replanned_commands,0) **FAIL**；不可把恢复上升称完整联合链通过。

连续物理总1.45s，25 native命令、2故障前terminal命令、304实际积分子区间≤5ms（包含事件边界和浮点末尾短段）；不跳过空窗、不重置plant。实际path39违反0，最小0.1084639；几何20最小数值下界0.02162973。long-double ZOH对照max2.743e-14≤1e-10；独立Python逐段实际控制/状态/path/terminal/gap/interval对照max3.553e-15；central point差5.551e-17≤1e-12；native同输入float32 oracle 25条差0≤5e-5。重复构建/重放不是新独立实验样本。

末态足端gap约0.121634m、相对法向分离速度0.058494m/s、切向速度9.805e-5m/s、姿态误差1.270e-7rad、相对角速6.349e-7rad/s。smooth冲击代理J=7.186e-8Ns、E=1.335e-15J、separation=0.0584945m/s；此为恢复后pre-contact评价，actual_touchdown=false、landing_success=null、无实际touchdown误差/反弹/settle/窗口内外事件，不能称低冲击着陆成功。恢复判据1/1合成序列，重新COMMIT0/1；不作为正式统计样本。

## 测试、失败与复现

|实际检查|结果|
|---|---|
|新增GTest|4/5 PASS；成功重新COMMIT验收FAIL保留|
|同源完整CTest（standalone_final）|14/17 PASS、2 FAIL、1依赖Not Run、exit8|
|最新ledger目标CTest|GTest FAIL/Python依赖Not Run、exit8|
|独立直接Python ledger|exit0；仅连续物理/math/lineage核验PASS，recommit_acceptance_pass=false|
|原window依赖|12/12 CTest、200 GTest PASS|
|原native|9 GTest/float334 PASS，原double23条FAIL/max2.314e-4>5e-5|
|原NMPC/预检/固定ROLL/冻结HEAVE|22/22、6/6、两个qualified replay exit0|
|AGENTS隔离symlink包级|571 GTest/33 targets、原始604，0 errors/failures/skipped|

新协议完整API16次mean13.367ms/P9530.448ms/max43.838ms，50ms miss0；native调用单独记录microsecond量级。本次原window-task完整APImax53.8328ms、miss1/101，原protocol max51.2057ms、miss1/153；全接口50ms资格仍FAIL，旧53.651/102.090/52.576/56.582ms失败保持。零延迟offline采用不含真实transport/rate-loop/WCET。

初次父CMake未find_package(GTest)导致imported目标不可见，配置exit1已保留，补齐父依赖发现后隔离配置/构建通过。初次测试在无可行窗口时盲发第二次ACCEPTED而中止，原输出/source保留；修正为只有原owner真实HANDOVER_REQUESTED才能记录结果，并继续到原有限WAIT，未改原失败输入/门。首独立参考的时间容差错误地把采用前浮点短步匹配成未来控制；改成严格采用时间/等时查找，原数值门不变，错误源码/exit1保留。最后仅补齐实际attempt状态/原因ledger，控制函数和完整物理轨迹与前一轮逐值一致；整体recommit FAIL保持。

完整17入口新目录按指南§22实际可复现，预期非零；最新standalone_ledger仅构建新target并运行两个新入口，不冒称全部17入口重跑。独立评价在fixture失败后用新输出直接运行：

```bash
/usr/bin/python3 src/aruco_precision_landing_cpp/test/contact_recovery_offline/test_recovery_reference.py --build build/contact_recovery_handover_20261011/standalone_ledger --output build/contact_recovery_handover_20261011/new_independent_output.json
```

run.py保存argv/env/退出码/耗时/log SHA，regression.py和package_required_tasks.py保存完整回归编排；safe audit只允33纯C++targets，source ROS+消息workspace、--symlink-install/compile_commands，未启动节点、launch、PX4或SITL。原unused parameter warning保留。

## 保护和未完成

10个直接相关文件；16旧证据树/41,971文件、范围外dirty、index、branch/HEAD和PX4 HEAD/dirty状态按前后快照验证，详见RUN protection_comparison/verification；无stage/commit/push。最后source、compiled dependencies及所有日志/配置/结果均SHA归档，原failed request及所有初次错误保留。

下一实现为在此固定输入和原严格coverage门上构造保留不确定性/执行误差余量的候选，独立验原path39/terminal42/生成导数/ROLL/HEAVE/六场景/消融/history，不调tol/缩error/改变T/换初态制造PASS。还需多场景恢复、更多非重叠机会与重选、延迟/期限/执行失效及原完整baseline公平任务；真实校准/参数/执行模型/PX4唯一消费方/实际采用时钟与碰撞/反弹/稳定性未验。runtime/formal=false、真实H=0，所有原禁令保持。
