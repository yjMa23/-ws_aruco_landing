# 独立物理接触合同验证

2026-10-16；RUN build/contact_physical_contact_contract_20261016，父索引748f5f76d18ce07408cee50781030019e3e46ca2b30a94f60a407dda04683577。GOAL ACTIVE，完整离线未ACHIEVED，landing_success=null。

用户批准的独立物理阶段已实现并实际运行：旧Tc/39/42与原FAIL不动，事前冻结新首触窗[Tc+.020,Tc+1−.100]、结束Tc+1、100ms驻留/.1N/原物理。固定时间归一化反馈频率8/(1−.020−.100)=9.090909090909092rad/s；没有频率搜索或按结果改窗。旧默认8rad/s保持。理论、构建和preregistration在实现与试验前留存；重跑从原5m、600原forecast、actual previous及原完整history开始。

新旧两种完整controller均实际15550步；两空目录的新策略完整轨迹/输入/所有311 ADOPT字节相同（682份文件同一，39个求解/任务summary仅原四计时字段不同）。旧默认完整回归相对父682文件字节同一、39仅计时不同，仍原Tc外首触/反弹/82ms采样FAIL。新策略与旧策略的600源/全部request同一，38份求解记录除计时外同一，原291次native/terminal ADOPT及POSITION确认前14570实际步逐字相同；之后真实采用的新反馈才使状态变化。检查器首次错误要求新旧结束状态summary全同，已保留失败并修正为新/复现summary全同、新/旧只允许末状态/末控制/物理指标与计时差，不排除任何求解字段。

新首触1015.3039288616823s，位于预登记窗口[1014.57,1015.45]；仍反弹、settled=false，连续100ms驻留可明确排除。独立binary64时间差上限0.0722897491455025686946100904606282711029052734375s，C++保守上限0.072289749145502583s。独立物理合同分类CONTINUOUS_DWELL_EXCLUDED、physical_contract_qualified=false。旧原Tc门仍独立拒绝；未把旧轨迹套新窗重判，没有将采样通过当连续证书。时间归一化假设未解决驻留问题，**该固定控制策略作为FAIL保留，不是修复成功**。

旧与新各727文件完整base+delta封存/逐完整成员实际恢复/fsync/重读SHA；复现新策略也完整727恢复。当前独立Python分别从恢复数据实际重积分：旧15550步/237接触后步/16440点，新15550步/247接触后步/16448点，逐当前测量/forecast/actual previous/受限命令核验，原所有状态/力/代数/积分/首触/能量/动量预算通过，新公式由独立实现重算。原始负path/terminal诊断不删除；完整maxima、事件和分段耗时均在independent_*.json。数学通过不等于新控制合同成功或未见controller资格。

两套各23项C++（10控制/两种窗口/固定公式、3原数学、10时间/否定边界）和6项Python通过，15550行原clock与原golden字节同一。全workspace另外新隔离build/install、固定solver与按父档案实际恢复的固定VRX依赖：3包791 tests，0错误/失败/跳过。首次C++非法值fixture混float/double的编译失败、首次summary检查器scope错误及三次完整GTest exit1均留证，没有删FAIL。首次metadata组装重复选择generated目录中的依赖记录而触发断言，失败脚本/日志保留；已只选生成源/配置并排除CMakeFiles对象，未改物理/测试数据。无新依赖或生产/common源码变更，无运行ROS/Gazebo/SITL。

新312周期API mean/P95/P99/max=0.615261760/3.304892750/13.324694250/24.561708ms，含实际plant/I/O=6.656650753/9.523005650/18.890759340/30.219453ms，0次50ms超时。旧默认312周期max27.198443/32.813025ms、0miss。复现完整分位统计另保存；不包含像素上游、未见/非对齐或WCET资格。

新23.4s实际轨迹回放视频来自恢复后的15550步，采用过去最近状态而不插值；几何逐脚核验、全帧编码/ffprobe/完整解码及首触/反弹/末帧人工视觉检查留证。视频明示新窗内首触仍反弹、72.3ms上限FAIL；不是SITL/实机录像。

后续仍须在冻结这次失败输入与原history的基础上修复接触续控/连续正驻留，推进完整观测窗口/owner/NMPC、未见、非对齐/完整上游和共同三成本/冻结基线contact矩阵。不能重复调频/延长时长/.1N/改物理/改旧门或用恢复退出替代。所有dirty、sole staged、baseline/旧新FAIL、GT边界和运行禁令保持；无stage/commit/push。命令/env/退出/log/源码/二进制/档案/恢复SHA见同名EVIDENCE_INDEX。
