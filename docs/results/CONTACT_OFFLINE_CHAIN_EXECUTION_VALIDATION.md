# 共同离线执行、连续恢复与一般机会选择验证

2026-10-12。**OFFLINE_FIXED_TASK_TIMING_AND_RECOVERY_REPRODUCED; GENERAL_SELECTION_AND_CALIBRATION_FAILS_REMAIN**。原固定机会48组的六完整超时与42恢复slew问题已在新显式策略下实际处理；一般20端点任务及独立消融仍有失败，当前离线阶段未完成，GOAL active。

编码前[I/O与执行验收](../reference/CONTACT_OFFLINE_CHAIN_EXECUTION.md)、[一般候选与选择合同](../reference/CONTACT_GENERAL_OPPORTUNITY_INPUT.md)，复现入口见[指南§32](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。RUN `build/contact_offline_chain_20261012` 保存命令、环境、退出码、日志、源码/依赖SHA、三组48行CSV、完整request/result索引、独立JSON、所有初轮FAIL及归档索引。归档完成判据是本RUN `manifest_verification.json`，不能以单个C++ PASS替代控制器或GOAL验收。

## 修复与输入保护

`use_fixed_step_nominal` 默认false，实际nominal SQP显式alpha=1，原初值/history、模型、Hessian/guard、100迭代、KKT/动态/39/42/coverage与时限不改。[六原请求模块](CONTACT_NOMINAL_FULL_STEP_VALIDATION.md)保留原MERIT raw2和逐字节请求；四A-UNC Bound，两其他消融仍原outer CoverageRejected，无witness。主任务只在新的显式test配置打开，不影响production或冻结基线。

独立 `RECOVERY_GOVERNOR` 在post-request POSITION反馈后把原native请求与实际previous交原绝对/增量门，首30ms按比例1.8N/.09radps，后50ms沿原3N/.15radps。原native请求完整保存并作为负对照，未修改native内核或重分类原42负样本。独立控制reference沿实际governor rate积分，不以native desired quaternion替代采用reference；原20ms切换空窗、checkpoint与.8s预算保持。[19原恢复入口模块](CONTACT_SLEW_RECOVERY_VALIDATION.md)通过后才接入共同实际反馈链。

三组实验各8方法×6原场景，共同源3,600文件/723,600节点与上一封存逐字节相同；三个冻结baseline的native/actual steps/15未提交边界trial共51文件每组一致，合计153文件比较通过。原5m COM初态、33物理参数、29.43N映射、.05s ZOH、.005s评价、30s预算和所有门保持。后继proposed反馈变化来自实际采用，未替换失败输入；旧六超时、42恢复负样本和所有历史FAIL保持独立封存。

## 完整实际执行结果

| 开发实验 | 实际小步 | terminal采用 | governor采用/实际步 | 完整>50ms | 完整max ms | 恢复path负样本 |
|---|---:|---:|---:|---:|---:|---:|
| 原固定机会+新nominal/恢复，独立Release | 175,646 | 180 | 158 / 1,548 | 0 | 26.070264 | 0 |
| 一般20端点，原最早搜索 | 170,689 | 0 | 7 / 69 | 24 | 957.673506 | 0 |
| 一般20端点，显式较长时域优先 | 172,797 | 180 | 50 / 480 | 15 | 161.992127 | 0 |

固定机会full与A-UNC五运动各18次terminal，均到原T1014.65；25恢复/15模型域退出/8预算到期，329诊断全部raw0。恢复path39最小.0322967902、20维连续几何数值界最小6.070604mm，实际独立重放通过。第一次共同运行结果同175,646步/180采用/158恢复，完整max26.184218ms/0miss；随后空目录Release补齐连续几何记录/P99，旧输出不覆盖，重复不计独立样本。

一般输入从同一forecast的四通道H、source exact coarse endpoint生成全部20候选，不用人工T、运动相位或evaluator标签。默认仍最早实际Bound；同一pending在新tick实际重算，避免新更早机会重置确认。新增用例先实际FAIL（1000.9替换1001而继续WAIT），共享根因修复后PASS。COMMIT后绝对T锁定，所有失败仍无新命令/无直接plant推进。

升序实际搜索809请求：585 raw4、215 raw0、9 raw2，24完整超时/0terminal，全部原请求/结果/停止证据保留，不以raw4/raw2证明物理不可行。显式默认false `prefer_longest_horizon`只改变已校验同一候选集的搜索优先级，pending仍优先；新组500请求365raw0/135raw4，无raw2。full与A-UNC合计180采用，五运动各18，其完整max28.222715ms/0miss；A-CP/A-PRED/A-ATT各五场景仍完整超时，15项合计最大161.992127ms。单solver最大23.295395ms且0miss，说明当前剩余瓶颈是同tick多候选搜索/coverage与证据捕获，不能把子solver通过当完整实时通过。

原native正常路径49,890负样本三组都保持；terminal与新恢复不能替代其FAIL。所有actual足gap正，15碰撞trial均未提交；未测实际接触、false-safe、touchdown误差、反弹或settle，不称着陆成功。无长期WAIT安全优势声明、无消融物理收益声明。

## 独立重放与完整计时

三个独立Python重放不调用tested binary/native/solver，逐份核对source、COM→B、native float/history、实际RK4、39/42、candidate/采用身份、控制reference、owner请求/反馈/恢复事件。各组source最大2.220e−16、杆臂8.882e−16≤1e−12；native1.788e−7≤5e−5；plant1.421e−12、metrics7.276e−12≤1e−10，reference≤2.220e−16。固定组与较长时域组各1,710候选状态通过；新实际控制和每个FAIL全部保留。

固定Release完整16,931周期mean/P95/P99/max=.239983/.185304/9.120124/26.070264ms；window389次8.162551/20.368898/23.610465/25.798352ms；solver329次7.507089/16.398040/19.188187/21.558559ms；backend329次7.053299/15.730455/18.493875/20.794707ms。全部0miss，仅有限SYN开发域，不证明WCET或一般异步执行lag。

较长时域组完整16,674周期mean/P95/P99/max=.279182/.126858/3.528677/161.992127ms、15miss；window225次16.722570/131.904251/142.220124/160.150511ms、15miss；solver500次6.006109/15.739166/19.535985/23.295395ms、0miss；backend5.653493/15.127940/19.033409/22.787686ms、0miss。早退出按period_time合并CONTROL_PERIOD与ADOPTION_DEADLINE_REJECTED，同周期取max，不漏计或重复计数。任务后大型导出单列，不推进plant/owner；深复制、小记录、native仍在完整采用计时边界。

## 上游、消融与相关回归

新[模拟观测入口](SYNTHETIC_OBSERVATION_PREDICTION_VALIDATION.md)实测120 episode/36,120 origin/689,808残差点，保留3,272 invalid origin；两空目录Release与观测再replay/未来因果性/NaN拒绝/原estimator11测试通过，七输出字节一致。开发/校准/test身份分离，但八个calibration episode经验界的独立test覆盖.375–1.0，420行中282低于95%，**CALIBRATION_UNQUALIFIED**；没有转标deterministic，也没有将其交guard消费或冒充真实安全概率。此上游实验尚未接入完整可消费窗口链。

新[独立objective/capture消融](TERMINAL_IMPACT_ABLATION_VALIDATION.md)三臂实际生成及导数/FD通过、18原first request字节一致，1,820实际小步/182命令/2,169候选状态/3,097guard事件独立重放。FULL五运动完整1s，tracking-only仅COMBINED完整，impact-only全部提前停止；九raw2与18个reported solve>50ms保留。这沿原1s开发/zero compute-time协议，不是本共同50ms采用协议，不能称公平完整pipeline效果或消融收益。

相关回归RUN `build/contact_control_regression_20261012` 属于加入longest之前的精确源码快照：原25入口最新逐项20PASS/3原FAIL/2原NotRun，初轮新增旧oracle假设FAIL、修正单项PASS分别保留，未改旧XML。原protocol153完整tick最大52.405069ms/1miss仍FAIL；preflight6、NMPC22、固定ROLL/HEAVE、delayed机会12GTest/2CTest通过；安全33纯C++目标571GTest，colcon604/0errors/0failures/0skip，build/test/results全exit0，未运行launch/flight/包Python。

新增longest之后，主RUN新空目录对**当前源码**实际6/6 CTest通过：general4、window23、owner50+20 GTest，两个独立Python重放；26一般候选状态最大动态差2.689e−15。默认/拒绝/确认/失效重选保持。前一回归manifest明确snapshot-only，parent core变更引发的首封存核验FAIL保存，未把旧PASS推广为新源码全包资格。

## 未完成验收

仍欠一般窗口15完整超时、升序9数值失败及独立消融9raw2/50ms共同采用资格；带噪观测的合格仿真不确定性/可信时域、whole-trajectory联合覆盖、执行残差及其完整共同链；一般非重叠机会/错失/重选/连续恢复后再COMMIT、A-WIN/A-NMPC与既有window对照；GNSS/视觉/长失效完整任务；general lag/完整数值域、contact/impact/rebound/settle。旧reset/fresh1e−9、native ideal-double5e−5、WAIT重入锁、TRANS26及旧protocol FAIL保持。当前real_H=0、joint EMPTY，SITL/在线接管/动态接触/正式采集/实机禁令保持，不stage/commit/push。**GOAL ACTIVE，离线阶段未ACHIEVED。**
