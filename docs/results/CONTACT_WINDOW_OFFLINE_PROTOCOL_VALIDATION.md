# 多机会、有限等待与独立恢复检查点离线验证

2026-10-11。状态 **CONTACT_WINDOW_MULTI_OPPORTUNITY_OFFLINE_PROTOCOL_VERIFIED**。范围 `OFFLINE_MULTI_OPPORTUNITY_FINITE_WAIT_PRECONTACT_AND_RECOVERY_CHECKPOINT`；GOAL未完成。runtime/formal=false、真实H=0、joint registry EMPTY；实际触地次数0。

先登记[理论及冻结协议](../reference/CONTACT_WINDOW_OFFLINE_PROTOCOL.md)、[构建指南§19](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)和本RUN preimplementation_contract，随后实现实验。只新增protocol GTest/独立Python及standalone登记；原task/owner/point/prediction/coverage/rollout/binder/nominal/solver、package CMake、默认GN/guard OFF、qualified库与冻结baseline均未改。无新依赖、生产publisher、SITL或控制动作。

## 实际测试与协议

当前源码在全新 build/contact_window_protocol_20261011/standalone_final 从空目录构建，configure_final/build_final/suite_final全部exit0。新7/7 GTest、完整12/12 CTest通过；200 GTest=新7+原task22+owner70+math/binder101，另3独立Python门。原固定ROLLPITCH/冻结HEAVE请求qualified replay exit0、原预检6/6、原NMPC22/22 CTest通过，原六场景/四消融/warm-cold-reset/history与A-CP失败断言保持。AGENTS source ROS+消息workspace、symlink-install/compile_commands隔离包级565/565 GTest+33/33 CTest（原始计数598）无失败/错误/skipped；只跑审计33纯C++targets，未运行launch/SITL。旧unused geometry_proximity_candidate警告未改。

原STATIC/TRANSLATION/HEAVE/ROLLPITCH/COMBINED逐一执行完整1000→1001/20周期。共同原初态/previous/physics/deck参数与packet不改，WAIT各搜索[下一coarse端点,1001]：短T实际solver拒绝，然后1001实际Bound；两不同tick确认才COMMIT。COMMIT后候选列表给另T，仍只锁1001，以当前独立plant反馈重求解N18→1并经原owner首/后续门消费真实u0。前两周期独立POSITION approach已存在输出保持，后18周期terminal。必要screen或ACCEPTED不能产生命令，不能由候选结果推断触地。

EMPTY_WAIT与OMITTED各完整0.5s/10保持周期，在1000.5预算耗尽进入RECOVER且当次0command/0plant推进。OMITTED故障注入空列表，独立audit从首次共同当前状态真实绑定T1001，保存原request/result与实际正path/terminal coverage；未反馈给task。标签missed_feasible_list_omission=1仅证明候选漏列负例可检测，是确定性合成故障，不是实际错失概率或fair baseline比较。

MANUAL在1000.2人工中止，此前4周期/2terminal；SOURCE_FAILURE也在1000.2输入tail/OOD，原预测门拒绝、清history/generation增加，此前4周期/2terminal。EXHAUSTED完整STATIC后到1001，足端仍positive gap且无touchdown确认，严格RECOVER、无新命令或推进；不延长锁定T/虚构DONE。5个stop事件全部0command/0advance，原状态保留。

SOURCE_FAILURE之后独立恢复请求1000.202、真实测试DTO post-request POSITION sample/receive约1000.209/1000.21、显式ack1000.211分别成功；原owner transitions的实际时刻/序号/epoch/模式/意图/控制权已保存并独立核对。**1000.2→1000.22切换空窗没有物理模拟**，不宣称整段mission连续恢复或PX4采用资格。只从明确post-feedback synthetic检查点（失败停止actual状态）于1000.22开始完整1s/20周期独立vertical PD，目标NED z=-0.35、kp4/kd3、原质量/重力、rate0，无NMPC输出回注、无terminal重新激活。实际上升88.122mm，通过原path控制幅度/差分、geometry和至少50mm上升验收；末terminal42最小margin=-10.1611照实保留，恢复运动不验收接触capture。

新协议合计10个确定性episode（EXHAUSTED复用了STATIC条件，不是独立随机样本）、168个实际控制区间=112 terminal+36独立approach保持+20独立恢复，1,680个0.005s小步。原task另有自己的5完整/1拒绝记录，不累计成新统计样本。每个新terminal command等于当次原candidate u0；原source/reqseq/epoch/T/x0/previous及positive witness完整核对。

## 实际接触前评价

五主场景precontact envelope完成5/5；实际landing_success、contact_inside/outside、false_safe_contact、rebound、settle均未测量，不填0或100%假值。下表是T时实际plant评价，足端gap正；J/E/separating为smooth代理，不是冲击或反弹实测。

| 场景 | 足端gap mm | 接触点XY误差 mm | 足端最大法/切速度 m/s | 姿态/角速度失配 rad, rad/s | J Ns / E J / separating m/s | path39 / terminal42最小margin |
|---|---:|---:|---:|---:|---:|---:|
| STATIC | 4.348–4.349 | 0.0085 | 0.0000970 / 0.0000038 | 0.0000014 / 0.0000217 | 0.0001934556205 / 9.678174e-09 / 3.898663e-05 | 0.0217405 / 0.0217405 |
| TRANSLATION | 4.348–4.349 | 0.0085 | 0.0000970 / 0.0000038 | 0.0000014 / 0.0000217 | 0.0001934556205 / 9.678174e-09 / 3.898663e-05 | 0.0217405 / 0.0217405 |
| HEAVE | 4.346–4.347 | 0.0084 | 0.0000970 / 0.0000038 | 0.0000015 / 0.0000217 | 0.0001934419522 / 9.676806e-09 / 3.898695e-05 | 0.02173219 / 0.02173219 |
| ROLLPITCH | 2.950–5.783 | 1.9489 | 0.0009662 / 0.0037754 | 0.0086387 / 0.0052625 | 0.0001907349607 / 9.417685e-09 / 3.904861e-05 | 0.01475044 / 0.01475197 |
| COMBINED | 3.399–5.322 | 1.0308 | 0.0006819 / 0.0025353 | 0.0059253 / 0.0035907 | 0.0001914612523 / 9.486628e-09 / 3.903145e-05 | 0.01699685 / 0.01699685 |

新协议全部**已模拟区间**actual sampled path violation=0（原1e-8数值门）；五主场景actual terminal42均正。独立重算每interval原20个gap/footprint的NUMERICAL_INTERVAL_ENVELOPE二阶下界，最小值2.887861mm正；它覆盖本协议ZOH几何的数值域，未资格化全部path39连续域、libm/ODE formal误差或未建模切换空窗。

独立Python从原JSON核对候选排名/固定T/请求与反馈/真实u0/无失败推进/遗漏audit隔离，并以独立RK4/long-double解析ZOH重放168个区间；1,096个terminal candidate coarse状态对照，完整实际39/42、杆臂p/v/R/omega、smooth/raw impulse/energy/separation与恢复控制公式也核对。最大独立误差8.11623684926e-12；实际1e-10、candidate closure1e-8、原约束1e-8预算未改。

## 耗时、失败与复现

当前协议153次API完整返回后调用mean/P95/P99/max=7.550/22.732/29.652/52.576ms；含实际候选搜索/solve/coverage/owner/输出，排除constructor/source输入生成、外部feedback刷新和落盘。144个task实际backend记录mean/P95/P99/max=6.653/20.086/27.246/47.849ms，另独立missed audit不混入。50ms miss **1/153**，1s离线开发门通过，实时/WCET不通过。导出修正首个通过协议的56.582ms miss记录与上一task历史50.289/50.105ms均保留；后一次较快不抹除旧记录，也不放宽门。

首轮suite exit8，新7例2通过/5失败：新snapshot helper错误地先创建空文件，原独占exporter正确拒绝覆盖。保存原implementation/失败sources/XML/log/cases后仅修正新helper，输入/control/算法/阈值不变；standalone_export完整12门实际通过。随后补全实际missed coverage和owner transitions，先登记audit_completion_contract，仅增强导出/独立核对，standalone_final再从空目录完整12门通过。未覆盖失败或删掉测试。

当前GCC11.4、Eigen3.4、GTest1.11、CMake3.22、system Python3.10.12/NumPy1.21.5；原NMPC脚本pinned venv NumPy1.26.4/acados、qualified landing只读不变，无依赖升级。指南§19给出完整新RUN命令；regression.py/package_required_tasks.py及process/result/log记录原输入路径、argv/env/退出码；所有cases和JSON独占，复现必须新目录。

10文件白名单；12历史树、范围外dirty/untracked、index/HEAD/branch前后保护必须PASS，source/artifact manifests、actual_facts_final与qualification_decision收口。无stage/commit/push/reset/clean。

下一步完成不间断恢复切换/再规划的实际离线执行模型，冻结Rule/Relative MPC/PIRMPC共同执行与可用信息的公平适配/对照及必要window/uncertainty/contact/attitude消融。真正window-inside/outside contact与false-safe、执行残差/50ms资格、真实联合校准/H、PX4唯一发布/采用、碰撞/反弹/settle仍未完成；全部现有运行禁令保持，真实H0不救援调参。[[GOAL:CONTINUE]]。
