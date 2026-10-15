# 前瞻候选控制rollout与联合误差传播：验证报告

日期2026-10-11。状态 **CONTACT_CANDIDATE_ROLLOUT_NUMERICAL_WITNESSES_VERIFIED**，仅`OFFLINE_KNOWN_SYNTHETIC_PROSPECTIVE_CONTROL_ROLLOUT_NUMERICAL_ENVELOPE_ONLY`。最终GOAL未完成。runtime joint/contact/execution仍EMPTY、真实H=0，runtime_qualified/formal_roundoff_qualified=false；same-result/source/generation任务绑定尚未资格化。新solve/command/plant advance=0。

## 实现与前置契约

[理论](../reference/CONTACT_CANDIDATE_ROLLOUT.md)和[构建§16](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)先冻结，qualification_contract记录新源码不存在及数值门。新增ROS-free ContactCandidateRollout、普通GTest、stream probe及独立NumPy/Decimal参考；只复用已验nominal、point、prediction与continuous coverage，package仅新增source与测试注册，不修改这些旧模块、求解器、默认配置、生成库或冻结baseline。

输入为已ingest同source dense prediction的guard、当前COM state及p/v/SO3球、实际previous控制/球、1..20个held controls/current推力/rate球、含每切换边界的绝对时间/forecast index网格与terminal begin。最多256 forecast points/255 cells，正cell时长≤0.01s且仍满足旧0.05s连续门；current初始anchor必须等于now。缺switch节点/倒序/空洞/末端不完整、source/reset/clock/H/stale异常、非法state/physics/球均无partial plan或可消费下界。模型仍ideal held thrust/body-rate，只有显式known-synthetic协议；任意clock drift/独立jitter/PX4 lag与真实采用未建模。

从当前x0按实际wire时差连续RK4积分完整u，保持原controls；不读取actual未来state，不在coarse solver节点reset。SO3球按theta+rW*dt，区间最大theta产生推力/姿态加速度误差界，再积分扩大p/v球；同一未知初始state和held-control draw贯穿整段。首previous取实际entry，其后取上一held mean/球，两侧切换分别进入旧coverage。每步p/v/SO3各加固定1e-10数值预算，正项outward；这个预注册开发余量无formal ODE证书，独立解析对照超预算即失败，未增余量救援。

完整plan经原ContactApproachCoverage后才暴露。valid只是结构/计算合法，负/未分辨margin保留且不可当窗口或COMMIT；无solver/history/控制执行副作用。上游必须拒绝原非VALIDATED_CANDIDATE/null，核心数学API本身不证明真实backend provenance；后续任务仍要将request/result/T/source/generation与witness绑定。

## 实际门与独立参考

| 本轮实际验收 | 结果 | 权威证据（新RUN下） |
|---|---:|---|
| 新rollout GTest | 18/18 | standalone_final/contact_candidate_rollout_test.gtest.xml |
| 原coverage/guard/point回归 | 23/23、25/25、12/12 | standalone_final对应XML |
| 完整standalone入口 | 6/6 | standalone_final/ctest.xml；final_suite.result.json |
| 独立开发请求（含完整1s） | 100/100（20个完整1s） | standalone_final/independent_reference.json |
| joint端点draw支配检查 | 9,920/9,920 | 同上 |
| 单调/独立拒绝请求 | 300/300、8/8 | 同上 |
| Decimal严格半径/h/M及解析ZOH | 开发5,140 steps；历史53,100 steps | 两JSON、无正容差 |
| 安全纯C++ package GTest/CTest | 565/565、33/33 | package_results、33个XML及Test.xml |

raw colcon598=565例+33包装；新18及原23/25/12包含于package，重复构建/包装不当独立样本。18例覆盖完整1秒200cell、控制切换左右限与真实previous球、容量/缺端点/缺switch/重复/倒序/未细分网格、index、state/physics/球非法、terminal跨hold/非零时间支持、source/epoch/reset/stale/H0/phase前后缀、合法负值、初始和控制球单调、overflow/非法round mode。最终6门包含四GTest及development/history两个Python门。

独立开发seed2026101104，80个短请求及20个完整1秒；NumPy不调用C++模型/solver，独立RK4/球公式与原独立contact/coverage参考比较。joint初始p/v/SO3 draw、每hold固定推力/rate draw及解析甲板扰动沿完整future控制序列传播，端点state须在新球内，cell下界须支配相应joint端点path39。连续cell曲率形式复用已验模块，未把这些端点抽样当新形式化连续/概率证明。300单调请求不允许球增大时margin放宽或false→true。

Decimal90位由精确binary64输入递推每步theta/p/v充分半径，严格要求C++半径≥参考；原h/M同样严格。独立long-double解析ZOH与mean比较必须位于零物理误差的累积数值预算内。开发mean最大逐值差2.2204e-16，半径1.1493e-16，margin 3.1974e-14；解析p/v/theta最大[7.973257864784381e-16, 1.2794688166302258e-16, 2.0965229492172744e-17]。这是development确定集合实现验证，没有formal calibration、pristine held-out或安全概率主张；旧point SO3/Eigen/libm/ODE的总误差资格仍未完成。

## 新前瞻witness与旧拒绝的关系

原粗candidate/source时间契约仍只读，原471个严格cell>0.05s、66个超H端点拒绝继续由旧报告/hash保留。**本轮没有将旧拒绝改写成PASS。** 新证据采用预先冻结的dense known-synthetic forecast协议：原request wire控制切换边界十等分，原controls/x0/physical/previous不变；relative tau=wire-origin，在该wire时间独立评价已存在显式synthetic解析future provider。channels H仍1s，epoch/request_sequence沿原request，guard是每row独立generation1，非persistent runtime资格。新完整未来状态由held u重积分，未使用原episode actual未来samples；新packet/stream身份、旧request/result/z/u/time/SHA同时保存。

只读原六场景/四消融344个episode/request/result，加旧coverage历史报告=345个源文件。原167请求包含165成功candidate及2失败/证书；165 controls×三物理球=495新rollout，全部合法计算，17,700原control区间细分cell records/每球，共53,100。原失败A-CP request5 raw2/NOT_CONVERGED/candidate=null，INFEASIBLE零command证书均不组装rollout；没有假控制或actual plant推进。

原KKT≤1e-7/elapsed≤1s、active-N/finite-cost/初始state/history/原0.05s RK4动态沿原门独立核对；最大原initial/dynamics/history差[0.0, 1.6624479570737094e-12, 0.0]，门1e-8不改。新source边界相对原forecast最大差6.8279e-15；新refined mean相对原coarse z最大差6.4285e-10，这是新积分/时差的实际差，不把原z改成新mean或放宽旧closure。新mean与独立解析ZOH最大p/v/theta差[6.762973996993411e-14, 1.908030363206848e-14, 9.440325820011989e-17]，小于已提供数值球；新margin最大参考差8.6153e-13。

| 原场景/消融controls的条件记录 | 零/小/大球新联合正余量数量 | 说明 |
|---|---:|---|
| SYN_STATIC | 20/20/0 | 每个request完整剩余后缀均验path/terminal |
| SYN_TRANSLATION | 20/20/0 | 同上 |
| SYN_HEAVE | 20/20/0 | 同上 |
| SYN_ROLLPITCH | 20/20/0 | 同上 |
| SYN_COMBINED | 20/20/0 | 同上 |
| A-FULL | 20/20/0 | 条件重复对照，不当独立实验 |
| A-ATT | 20/20/0 | 原消融含义保留 |
| A-CP | 0/0/0（5个原成功candidate） | 新full-contact path/terminal拒绝；原第6请求失败另列 |
| A-PRED | 11/8/0（20个candidate） | 仅部分后缀正余量，边界/实际future目标不足拒绝保留 |
| SYN_INFEASIBLE | 无rollout | 原零command证书 |

总151/148/0为条件witness记录，不能称统计着陆成功率、false-safe COMMIT率或完整四态任务成功率；同T连续重规划/三球/重复消融并非独立随机实验。五原可行场景每个request的零/小球通过；首请求整1秒small最低path：ROLLPITCH约0.0052874、COMBINED约0.0075681、STATIC/TRANSLATION约0.0124929、HEAVE约0.0124926，A-ATT约0.0016590。大球全部拒绝，未裁负margin。A-CP原actual只有.25s且actual_terminal=null，A-PRED原actual名义完整1s成功仍是旧事实，均不被新不同scope结果替换。

新历史probe batch 2.2709s包括解析/序列化/数学，非完整solve、controller请求耗时或WCET。本轮未新运行acados/closed-loop/plant；原167完整请求的whole mean/P95/P99/max14.406/69.537/227.756/270.373ms仍见旧NMPC报告G节。原ROLLPITCH/冻结HEAVE/六场景/消融/warm-cold-reset/失败清history资格由不变历史证据保留，不是本轮重跑。正余量终端是precontact/capture surrogate，不等于触地、碰撞、反弹或稳定接触实测。

## 构建、版本、真实退出与保护

实际GCC11.4.0、Eigen3.4.0、GTest1.11.0、CMake3.22.1、Python3.10.12、NumPy1.26.4，逐命令版本存actual_facts.dependency_versions。无新依赖；standalone不requireROS/acados/CasADi，package沿ROS2 Humble/px4_msgs/OSQP1.0.0/OsqpEigen0.11.2已登记来源。先safe_package_audit33个纯C++targets，仅-R '_test$'；编译node但测试不启动任何node/launch/SITL。原unused parameter warning保留。

首次注册脚本exit1：误将现有多行ament_add_gtest写成单行匹配；只有三个新源码已写，CMake未写。initial_registration_failure保存原脚本/观察到的exit/error及SHA，随后按原多行风格只修注册。没有测试失败。首次unit4/4、首次完整6/6均通过；source_lineage_audit_contract在补齐原候选动态/history逐值核对及原epoch/sequence关联前冻结，before_source_lineage_audit保存首次Python/两PASS JSON。C++ core/tests不变，最终新standalone_final目录配置/编译/6门全通过。package_build/package_test/package_results全部exit0，不因纯Python审计补充重复C++运行。

新RUN=`build/contact_candidate_rollout_20261011`。精确argv/env/PID/exit/elapsed/log SHA在*.process.json/*.result.json/*.log；unit/reference/final、package与collect_facts等分开。复现依[指南§16](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)使用全新输出目录，JSON独占拒绝覆写。历史fixture缺失不得宣称integration；旧证据按原指南在独立目录再生并保留新身份。

本轮14文件allowlist；九个旧RUN、HEAD/branch/全部index、范围外dirty/untracked源、默认配置/qualified库/冻结baselines与失败输入核对不变。最终protection_comparison_final/source_manifest_final/artifact_manifest_final/actual_facts/qualification_decision/evidence_summary存新RUN。未stage/commit/push/reset/clean，未运行SITL、PX4接管、动态下降/contact、正式采集或实机。

## 剩余工作与下一动作

已有未来控制rollout数值正余量证据后，下一步实现必要reachability与同request/result/T/source/epoch/generation/sequence的witness绑定，再实现有限窗口选择及WAIT/COMMIT/RECOVER/ABORT任务、独立恢复/人工中止/时钟与超时门、完整新离线闭环和冻结baseline公平统计及必要消融。不能以接口bool或长期WAIT代替任务验收。

旧point/libm/ODE正式roundoff、真实联合预测/执行残差及可信时域仍未资格化；原10/10 NOT_CALIBRATED/H0不可救援重调。真实PX4采用/唯一控制权、执行模型以及触地/反弹/稳定性仍需授权与独立证据；该模块不解除任何禁令。当前 [[GOAL:CONTINUE]]。
