# 接触不确定集合收紧实现验证

2026-10-11。状态 **CONTACT_UNCERTAINTY_POINTWISE_IMPLEMENTATION_VERIFIED**，范围仅ROS-free、SYNTHETIC_DEVELOPMENT固定物理参数的点集合代数；完整窗口/四态/连续鲁棒任务链尚未完成。既有fixed-T名义NMPC资格、默认GN、guard默认OFF及冻结BL0/BL1/BL2保持。用户GOAL授权本轮离线实现/测试，既有SITL/PX4接管/动态下降接触/正式采集/实机禁令保持，未stage/commit/push。

## 1. 编码前契约与实现

理论：[CONTACT_UNCERTAINTY_TIGHTENING](../reference/CONTACT_UNCERTAINTY_TIGHTENING.md)，构建：[指南§13](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。新RUN=build/contact_uncertainty_tightening_20261011；preregistration.json/qualification_contract.json冻结于新代码文件存在前；两个审查补充各先更新理论与保存contract再修改实现。header/src加入已有aruco_landing_math，package CMake仅7行新增source与同名GTest；独立CMake/probe/NumPy不依赖ROS/acados/CasADi或新第三方。算法不调用solver、不发布控制、不读取GT topic，通用半径数据不提供真实来源/校准资格。

完整收紧四足几何、材料速度、姿态/角速度、控制限幅与历史slew及冲击代理，共path39/terminal42。位置/姿态/角速度球、杆臂、甲板旋转材料速度、时间半径/Lipschitz运动界与有效质量法向误差共同传播；不能用名义mass代替上界。所有解析margin取min(名义margin,lower)，不会把原门放宽。失败返回valid=false/NaN/feasible=false；有效负margin保留，不填假命令。

新增mean quaternion SO(3)入口|norm-1|<=64epsilon，原solver1e-8门未改。精确边界的独立数值判定分歧保留：最大margin差2.7756e-15，min=-8.6736e-16/0。更保守分辨门沿1e-9+2e-12*abs(lower)经验核验误差带，只有所有lower严格超过budget才feasible=true；误差带内numerically_resolved=false并拒绝。物理margin和独立矩阵比对容差未变。数值预算与集合边界均没有形式化总舍入误差证明，不能称安全概率。

## 2. 真正执行的模块与独立检查

最终新隔离standalone_resolved构建exit0，resolved_suite的3/3 CTest门exit0；C++12/12 GTest覆盖零集合/杆臂/材料速度/有效质量/非对角SPD/控制限幅与history slew/时间/全部半径单调/非法/溢出/SO(3)域及临界分辨。NumPy不导入repo model/solver，独立矩阵几何与全部39/42公式比较：200组非零、20组宽姿态[0,pi]球、11,000个expanded-set扰动（含轴向极值）、1,440条单调参考、200组零集合，最大公式差1.4211e-13，均通过原1e-9+2e-12*abs(ref)门；抽样支配1e-10/零集合1e-12门保持。development固定seed不是calibration或pristine held-out，有限抽样不是完备数学证明。

隔离colcon最终source再次构建并测试，安全审计30个纯C++targets，499/499 GTest、30/30 CTest；raw colcon529=499例+30包装，不能再加上独立12例作新实验。包含原contact/model/ownership/基线纯数学回归，均通过。旧NMPC source/model/config/generated library只读保持，本轮没有新solve，不把上一轮42/48/64数值门冒充本轮又重跑。

## 3. 旧完整时段证据的只读集成

覆盖原六场景和四消融，1,935 candidate nodes +1,825 actual samples=3,760点，另2条candidate=null失败/证书记录；合计3,762 records。每点零/小/大三集合产生11,280 probe rows；三条SYN_INFEASIBLE t0因原deck25m/s超出预登记5m/s envelope，INVALID+原因完整保留，不提高界或给它伪造margin。其余11,277 rows全部逐项独立复核，最大公式差7.5495e-15。集成pass表示公式、单调性、来源SHA及完整拒绝语义通过，不表示所有点可行。

小集合：UAV/deck位置/速度/姿态/角速度各1e-4对应SI单位；推力当前/前一1e-3 N、前一rate1e-4 rad/s、时间半径0；大集合各项100倍。运动界UAV(V,A,W,B)=(5,20,3,4)，deck=(5,2,3,1)，为显式development合同，不代表真实执行辨识。下表“actual terminal”仅旧episode success末态；A-CP未到T，只统计.25s prefix path，不冒充终端成功。

| 场景 | candidate/actual点数 | 全部actual path+实际末态terminal：零/小/大 | 各集合拒绝点数 |
|---|---:|---|---|
| SYN_STATIC | 451 | PASS/PASS/REJECT | 0/0/413 |
| SYN_TRANSLATION | 451 | PASS/PASS/REJECT | 0/0/413 |
| SYN_HEAVE | 451 | PASS/PASS/REJECT | 0/0/413 |
| SYN_ROLLPITCH | 451 | PASS/PASS/REJECT | 0/0/417 |
| SYN_COMBINED | 451 | PASS/PASS/REJECT | 0/0/415 |
| SYN_INFEASIBLE | 1 | REJECT/REJECT/REJECT | 1/1/1 |
| A-FULL | 451 | PASS/PASS/REJECT | 0/0/413 |
| A-CP | 151 | PASS/PASS/REJECT | 60/65/134 |
| A-PRED | 451 | REJECT/REJECT/REJECT | 33/52/450 |
| A-ATT | 451 | PASS/PASS/REJECT | 0/0/417 |


五个原可行场景在零/小集合全部actual path及最后actual terminal点门通过，大集合全部拒绝；这是点检查，不能从sample间隔推断连续robust安全。A-CP原raw2/NOT_CONVERGED、.25s/5command失败保持，无新命令。A-PRED原名义物理门PASS仍保留，其控制slew精确边界在新增数值分辨门下出现33/52个零/小集合拒绝点，不能删边界或改原失败输入救援；需要后续鲁棒witness避免零余量。A-ATT/A-FULL的点门与大型集合拒绝如表。

probe全批1.134s为只读代数/序列化时间，不是完整规划/求解耗时或50ms实时保证。本轮new solves/commands/plant advances均0；原实际完整求解时间仍见报告G（max270.373ms）。新点检查不重新宣称实际闭环、触地、反弹、settle或baseline正式对照完成。

## 4. 失败、保护、复现与下一步

所有首次失败保留：新手写夹具COM=-.232使足gap35mm而非预期5mm，初次10/12；按独立COM→foot=.197推导只修新fixture为-.202、保留source/XML/log，原阈值/冻结输入不动。历史N20兼容JSON省略candidate active_steps导致collector exit8；现仅当request显式N20且z21/u20完整才允许省略，缩短N不得默认。不可行证书是deck25m/s，collector最初误把必要envelope不一致归于UAV，日志/断言失败保留后只修字段判定。最后精确浮点边界失败用exact_numeric_boundary.json保留输入/全部输出，并加更严格数值拒绝门；没有改物理门、放宽参考容差或删掉该点。

自动审批首次预登记命令未执行，理由认为其历史脚本复制会改写旧evidence.py。实际改用全新evidence.py，不复制或编辑任何旧脚本；新RUN only创建已验证。保护快照覆盖Git HEAD/全索引/allowlist外源文件与六个旧RUN全量SHA/mode。全部新command/config/PID/env/exit/log/hash在本RUN，最终protection_comparison_final.json确认无变化，默认config与冻结library/source保持。构建工具/临时脚本归档以复现，不靠口头PASS。

权威产物：qualification_contract.json、preregistration.json、两个review contract、actual_facts.json、standalone_resolved/contact_uncertainty.gtest.xml、独立reference/integration JSON、resolved_ctest.xml、package三步resolved日志/结果和所有GTest XML、exact_numeric_boundary.json、initial_module_failure/pre_review_math/pre_resolution_gate、最终qualification_decision/protection/evidence_summary。新复现严格采用新目录，按指南§13命令即可构建三门（旧完整证据只读必须可用）；结果文件exclusive不得覆写。

**下一依赖**：source/age/epoch/trusted-horizon fail-closed adapter及时间误差集合资格；连续鲁棒approach tube（节点不能替代）；必要reachability+同T完整validated witness；WAIT/COMMIT/RECOVER/ABORT有界离线任务与独立恢复；完整任务/冻结baseline公平对照。真实校准held-out10/10 NOT_CALIBRATED/H=0、PX4接口/执行模型/接触评价仍阻塞各自真实验收，持续推进不依赖它们的离线链，GOAL未完成。
