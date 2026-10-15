# 冻结基线视觉后垂直任务与接触前闭环验证

本轮状态：**FROZEN_BASELINE_VISUAL_PRECONTACT_WIRING_REPRODUCED_WITH_SAFETY_FAILURES**。完整权限实际生效，所有写入/构建/离线测试直接执行，无审批请求。新增 test-only 接线复用原水平 bridge、CV predictor、reactive window、relative/final descent、touchdown detector 和 native 内核；冻结原类、参数、QP、reset、节点未改。理论及构建先于编码，见[合同](../reference/CONTACT_BASELINE_VERTICAL_TASK.md)和[指南§28](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

这是视觉接管后的原primitive接线，不冒充GNSS/相机/估计器、原完整node或公平着陆比较。原control_timer先任务再检测，当前任务消费上一周期检测结果；使用/更新后的检测结果分别记录。新任务保留double位置目标，最后发布才转float，原hold-last重新生成POSITION并清全部FF，不能把此原有效任务输出与failed NMPC零新command混同。独立输入land-status只给合成airborne，评价gap不流入触地flags。

## 实际运行与边界

三个原source profile（Rule/Relative MPC/PIRMPC .25）×五原bridge运动、各fresh实例，新预登记COM(.04,−.025,−5)、Rx(.005)Ry(−.007)、原29.43推力映射。原YAML下降/final flags=false未改；只在known-synthetic fixture显式true。phase由原window/height/evidence驱动，无原适配测试的固定terminal schedule。每.05s实际native指令、10×.005s独立plant；预算30s。

15段全部在15.95–16.145s到达尚未提交的下一步foot gap≤0边界，停止并保存trial；实际最后状态gap仍正。合计4,819生成指令、48,117实际小步、15未提交trial。不是15段完整30s通过，也不是实际碰撞/触地，landing_success=null。接触模型不具备冲击后响应，不能继续跨边界制造触地、反弹或settle。新时间轴和所有指令/actual/point/margins/trials保存，未裁剪native rate或改门。

|profile|STATIC终止s|TRANSLATION|HEAVE|ROLLPITCH|COMBINED|
|---|---:|---:|---:|---:|---:|
|Rule|16.045|16.145|16.125|15.960|15.955|
|Relative MPC|16.045|16.090|16.125|15.960|15.950|
|PIRMPC|16.045|16.075|16.125|15.960|15.980|

所有150个原path39负余量样本保留，最小约−.054832，首次是step221原推力增量门p29：新下降参考FF导致native增量超过3N。这是基线执行约束违反，不能用原node未设该门掩去。terminal42沿途48,073样本不满足，包含高空尚未抵达终端的状态，不能把沿途terminal诊断当全部路径违规。停止处terminal最小值范围约−.371884至+.001167；p/v/R/omega、4foot normal/tangent、J/E/separation及终端余量完整保存在independent_release/actual_facts和原margins。均为实际接触前指标，代理不证明冲击/稳定性。未与proposed共享完整初态/传感器/执行域，禁止论文性能排序。

## 新安全门FAIL与原接线独立确认

新8 GTest：7 PASS、1 FAIL。失败是OriginalRecoveryWaitLocksReentry，不删除或放宽。恢复到2m后WAIT设置锁，原may_start_descent检查锁，但continue_relative_height_hold仍调用原relative controller，update_relative_descent传window_open也未检查锁。窗口再次开启后step140，状态WAIT/locked=true的h_ref从2m下降到1.985m；step239为.671m。原Window/RelativeDescent类的手工node接线与新任务每周期1e−9门一致，独立Python scalar240周期也复现，确认是冻结原分支行为，未改原节点。该新安全资格FAIL保留；不能声称恢复重入安全或整个新模块qualified。

默认禁用下降、原分段/最终下降和terminal MPC停用、hold-last清FF/清history、原candidate冻结与下一周期确认handoff、人工中止/非法body/q/yaw/时钟零输出等通过。确认仅发handoff并停止本模块，缺失的touchdown-hold/contact stabilization未伪造实现。

## 真实测试和回归

空/tmp/contact_baseline_vertical_release_20261012 Release/compile_commands按指南构建成功。完整13 CTest为8 PASS/3 FAIL/2 NotRun、exit8：新重入锁、原bridge reset→fresh1.029e−6>1e−9、原native double rate最大.000231411533>5e−5；两个fixture依赖Python不运行保留。随后分别直接运行独立vertical及原bridge Python，均exit0；不修改CTest结果、不把直接数学PASS当安全门PASS。原六math入口和native float通过。

独立Python不调用被测binary/native，复算当前源、window/height/phase及原恢复锁行为、body杆臂/native float、全部实际RK4/foot/contact/39/42和边界trial。最大point/plant1.199e−13≤原1e−12/1e−10，native1.490e−8≤原5e−5，contact/margin6.253e−13≤原1e−10。原类接线与scalar参考不变更失败标准。排队检测修正前后的control/plant/point/margin/physical/trial/原恢复audit七文件SHA相同，当前原airborne条件下实际轨迹未变化。

AGENTS隔离colcon --symlink-install/compile_commands、审计33纯C++入口，build/test/result均exit0，571 GTest/33、raw604无failure/error/skipped；既有unused-parameter warning保留，未启动Python/launch/flight测试。NMPC/窗口/solver源码本轮无变动，上一封存RUN原22/preflight6/ROLL/HEAVE及六scene/消融/warm/cold/reset/history通过证据只读保留，不重复累计样本；全部旧FAIL不撤销。

4,819完整source/point→task→native实验API mean .057192ms/P95 .100876ms/max .384364ms、50ms错期0；2,734 called-MPC任务API最大.379958ms。计时包含当前源生成/反馈接线，但日志、plant评价/积分和独立回放在外；不是完整进程或PX4实时/WCET。proposed历史deadline FAIL保持，WCET=false。

## 失败留存、复现与未完成

首configure因父目录未导入GTest target退出1，修正leaf find_package；首build误用甲板quaternion字段名退出2，修正为原Up坐标字段并去掉固定Rx(pi)，原符号/场景不改。首新7测试6PASS/1重入FAIL保留；修正新adapter double cache、ShortLoss输入条件后8测试7PASS/1同FAIL。核对原control_timer后修正test-only detector的一周期队列及oracle，原节点不改，新增原类与scalar恢复核对保留FAIL。每phase源码/log/真实退出码保存，不能把当前SHA冒充早期failed编译输入。

RUN build/contact_baseline_vertical_20261012含所有命令/env/exit、source/dependency/artifact清单和review.patch；新大raw在/var/tmp归档，archive_manifest给出绝对路径/逐成员SHA，复现另选空build/output。保护91,313历史记录和scope外dirty/index/HEAD/PX4/冻结库及输入；不stage/commit/push，无SITL/接管/动态真实下降/接触/采集/实机。最终封存以protection_final、manifest_verification和archive_manifest为准。

仍欠原GNSS/视觉/估计/长失效恢复、接触后任务与完整公平共同信息/执行域对照和必要消融；原恢复重入安全门、reset/fresh及native double域保持未通过。冻结基线的失败可以作为比较结果，未经授权不改原实现。独立执行/contact模型、一般机会/延迟、真实校准及PX4接口资格仍欠；真实H=0/联合EMPTY，GOAL未完成。
