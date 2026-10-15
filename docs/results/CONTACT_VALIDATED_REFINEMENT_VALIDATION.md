# 同请求验证primal收紧策略与五场景终端时段验证

2026-10-12。状态：**VALIDATED_REFINEMENT_FULL_FIVE_TERMINAL_TIMES_REACHED_WITH_REMAINING_FAILS**。原HEAVE N8 MERIT失败请求逐字节不变，显式FIXED refinement通过；full五运动各18次实际terminal采用到原T1014.65，全组115采用/1,213候选状态/174,517实际小步独立通过原数学门。仍6完整周期超时、42 native恢复路径负样本，最终GOAL/实时/接触验收未完成。

理论与验收见[CONTACT_VALIDATED_REFINEMENT](../reference/CONTACT_VALIDATED_REFINEMENT.md)，构建见[指南§31](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。RUN `build/contact_validated_refinement_20261012` 保存完整命令/环境/退出码/日志、源码/依赖、CSV/JSON、旧失败及新失败；raw归档由archive_manifest.json索引`/var/tmp/contact_validated_refinement_evidence_20261012/raw_evidence.tar.gz`，封存判据为manifest_verification.json。无stage/commit/push、ROS/PX4/Gazebo/真实飞行，真实H0/联合EMPTY及原禁令保持。

## 修复依据和边界

原N8 nominal实际从N9 donor移位并reroll，2步raw0；同请求收紧的实际验证primal/cold dual采用MERIT，其alpha下降到.05764801，100步后res_stat2.9314e−7/raw2。没有将MAXITER缓存残差当作最终重算，也不以raw2证明不可行。

新增默认false的input.use_fixed_step_validated_refinement独立于offset1 delayed history，仅reserve及reservation build允许；只传入原solve_with_lower_bounds的显式选项，solver内部仍要求完整same_request_history身份和实际已验证primal。nominal维持MERIT，模型/Hessian/库/codegen、100迭代、KKT/动态/几何/覆盖/时限门不改。原delayed_history行为保持。未验证或失败迭代不供FIXED初值；非法未预留输入在solve前拒绝。

common test新增默认OFF CONTACT_COMMON_FIXED_STEP_REFINEMENT，仅为新明确合成实验打开flag；冻结Rule/Relative/PIRMPC、节点、YAML/native参数不变。失败仍无candidate/新命令或直接plant，原失败/history清除合同保留，不注入外部候选。

## 原HEAVE N8同输入模块验证

固定原ticks273–285的13份request/state/previous/序号，按原顺序实际求解，前12步仍MERIT以重建实际N9 donor；只最后N8策略对照。两组26份输出request与原JSON逐字节一致。

| 原N8路径 | 实际结果 | 完整candidate评价耗时（development） |
|---|---|---:|
| 原MERIT同请求收紧 | raw2、SolverRejected、无witness | 78.526519ms |
| 新显式FIXED同请求收紧 | raw0、Bound、真实witness | 4.968629ms |
| fresh cold新flag | Bound、首attempt RESET_COLD | 7.654310ms |
| 故障清history后cold | Bound、首attempt RESET_COLD | 7.565163ms |
| 显式reset后cold | Bound、首attempt RESET_COLD | 7.605553ms |

空目录development及独立Release分别4/4 GTest、2/2 CTest通过；未预留flag提前InvalidInput、无solver诊断。原MERIT raw2作为预期失败证据保留，而非删除失败门。独立Python核对原请求、actual raw/KKT/N/T/alpha1、原path39/terminal42及candidate动力学；含fresh/after_failure/reset共380状态，最大差1.9229539835463605e−13≤原1e−8。模块成功不证明其他请求、完整闭环或实机接口已验收。

## 同原48输入的完整有限任务

保持原8方法×6场景、原5m COM初态/姿态/hover、33物理/native默认/29.43映射/.05 ZOH/.005评价/30s预算、四误差通道.0001和控制误差.001N/.0001radps、唯一机会带[1014.60,1014.65]及T1014.65。所有3,600共同源/723,600节点字节同前；三冻结基线actual/native/trial及原首25请求共76项比较字节相同。后续变化由新实际控制产生，原失败请求/旧stage输出不覆盖或重分类。

| 方法 | 实际小步 | terminal采用 | 恢复退出 | 超时 | 预算到期 | 模型域退出 | 完整max ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| Rule | 22,880 | 0 | 0 | 0 | 1 | 5 | .075081 |
| Relative MPC | 22,867 | 0 | 0 | 0 | 1 | 5 | 1.472041 |
| PIRMPC | 22,870 | 0 | 0 | 0 | 1 | 5 | 1.483942 |
| full | 21,692 | 90 | 5 | 0 | 1 | 0 | 26.307504 |
| A-UNC | 20,804 | 25 | 1 | 4 | 1 | 0 | 109.431673 |
| A-CP | 21,215 | 0 | 5 | 0 | 1 | 0 | 18.639497 |
| A-PRED | 21,058 | 0 | 4 | 1 | 1 | 0 | 333.467783 |
| A-ATT | 21,131 | 0 | 4 | 1 | 1 | 0 | 78.992511 |

full五运动均18terminal，到原T后独立20ms旧缓存→原native POSITION，于1014.90达到原上升≥.05m/vz<0的恢复checkpoint；没有真实触地。A-UNC各scene实际采用1/3/18/2/1（另不可行0），其四raw0命令仍完整超时，不能把子solver成功当作采用。A-CP/A-PRED/A-ATT外层原门不移除，其失败/0采用保留，不能据此宣称物理消融收益或impact-only消融完成。

261当次solver diagnostics中260raw0/1raw2。唯一raw2仍原A-PRED HEAVE tick274/N19，请求SHA `1ecb1a1d707e0b33521348b79f70899a1853cb9b81b822d07fa0d7d90aff238d`不变；另A-ATT translation raw0完整超时。四A-UNC迟到terminal在采用前拒绝，分别1013.80/1013.90/1013.85/1013.80，完整62.771304/66.276798/51.690604/109.431673ms；全部请求/result/witness/拒绝事件保存，未替换输入或扩大预算。

总174,517实际小步、16,710生成native/16,708采用native，加115terminal，16,822 adoption实际消费；2生成native未采用、4合格但迟到terminal未采用、1原baseline零物理时长采用均分别保留。95授权恢复空窗子区间只重放真实缓存；NMPC失败调用0直接plant推进。15原碰撞trial未提交，所有actual足gap>0，不能称真实碰撞或着陆成功。

path负样本49,932：原native正常49,890（不可行49,488/五运动402），native恢复42（较上一RUN28因新增实际恢复增多）。恢复min path−.4670403015204514，原推力增量门FAIL不剪裁、不改冻结参数或伪称恢复安全。terminal及其缓存空窗负样本0，min path分别1.0100025826798031e−7/.026898837966185894。沿途terminal拒绝样本174,449单列为诊断。

48行metrics_actual_stops.csv和metrics_methods.json保存actual停止处p/v/R/omega、foot gaps、normal/tangent、J/E/separation、39/42、极值/状态/等待/恢复/求解耗时。指标条件于最后实际adopted command，零消费采用另存；预测终端不是实际触地。actual_touchdown=false、成功率/实际触地误差/false-safe率不可测，未测碰撞/冲击/反弹或稳定保持。

## 独立完整重放和计时修正

独立参考不调用tested binary/native/solver。全部共同源、请求/控制/epoch/cache origin、COM→B杆臂/native float/history、实际RK4/trial、39/42、候选/u0/N/T/KKT、控制参考传播/原跳变门及独立请求/反馈/恢复事件通过原门；验证1,213候选状态、115实际terminal采用，未使用测量姿态冒充命令参考。

source2.220e−16、杆臂8.882e−16≤1e−12；native1.788e−7≤5e−5；plant1.421e−12、metrics7.276e−12、reference1.110e−16≤1e−10。newFlag只改变实际通过primal的求解策略，不改变这些门。开发数据复用不构成新heldout或概率校准，真实H0保持。

旧统计只计CONTROL_PERIOD，漏掉4次terminal迟到直接break。已基于原ADOPTION_DEADLINE_REJECTED按period_time合并、同周期取max而不重复计数；原汇总/脚本源码保留，物理数据未改，独立重放重新退出0。最终完整miss=6，不能报告成2PASS制造实时资格。

| 计时边界 | 数量 | mean ms | P95 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|
| 完整controller/owner/native/深复制/小记录 | 16,829 | .261241 | .132262 | 333.467783 | 6 |
| window API | 315 | 11.111191 | 22.834638 | 329.999395 | 6 |
| solver API | 261 | 11.030884 | 18.588414 | 319.853905 | 5 |
| backend累计 | 261 | 10.499065 | 18.097848 | 313.045144 | 4 |

任务后大型导出380记录合计14.084861100s/max1.169042947s，不推进plant/owner/generation；小记录及深复制仍在hot边界。上述有限SYN样本不证明WCET、一般compute/adoption lag或真实执行资格。

## 回归与封存

原窗口/owner/guard/coverage/rollout/terminal相关25入口20PASS/3FAIL/2NotRun/exit8，原WAIT重入锁、reset/fresh1e−9、native ideal-double5e−5 FAIL保留；原vertical/bridge独立直接运行通过但不改NotRun。旧显式delayed_history多机会12/12 GTest、2/2 CTest及独立重放通过，新增flag默认false未改变原offset1行为。

原固定ROLL、冻结HEAVE实际replay exit0、preflight6/6、NMPC22/22（六scene/消融/warm/cold/reset/history）通过。包安全33纯C++目标571、原始604/0errors/0failures/0skip，symlink-install/compile_commands、build/test/results退出0；原warning保留，排除launch/flight/包Python。旧原N8 MERIT及其他所有历史FAIL仍保护。

隔离Release/compile_commands、原pins/当前dirty源码和依赖SHA、原13JSON fixture不可变检查、所有argv/env/exit/log及source快照保存；保护124,297历史记录、范围外dirty、Git index/HEAD和PX4、前一RUN归档。新raw放/var/tmp，不清理/重写旧数据；最终源/依赖/tar成员核验见RUN。

下一步仍需处理六剩余完整超时与42实际恢复slew失败，资格化连续恢复/控制接口；独立impact-only/tracking-only消融、一般窗口生成、校准/执行残差、上游完整任务和真实PX4/contact/rebound/settle未完成。原输入/门/失败保持，当前不解除任何运行禁令，GOAL保持active。
