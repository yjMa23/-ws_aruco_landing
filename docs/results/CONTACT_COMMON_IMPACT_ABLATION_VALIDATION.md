# 共同执行下的tracking/impact消融验证

2026-10-12。状态：**COMMON_OFFLINE_IMPACT_ABLATION_DELIVERED_WITH_DEADLINE_FAILURES；GOAL ACTIVE，当前离线阶段未ACHIEVED。** 对象为三臂独立48实验矩阵，均是显式known-synthetic、5m视觉后接近与接触前捕获/恢复；不是观测校准闭环、实际触地或真实安全概率。

## 冻结I/O及实际变更

编码/运行前的理论为[共同impact消融](../reference/CONTACT_COMMON_IMPACT_ABLATION.md)。三臂链接已独立生成/preflight通过的FULL、TRACKING_ONLY、IMPACT_CAPTURE_ONLY库，原canonical脚本、33物理参数、100迭代/KKT/curvature、原39/42/coverage/owner门保持。原8方法×6场景、600预测packet/场景、5m COM初态、姿态/hover、.05s ZOH/.005s独立评价、29.43N映射、30s有限预算相同。输入仍是.0001四渠道/初态误差、.001N/.0001radps控制误差的原显式合成源，不能冒称模拟观测校准界。

全部20原端点保留，较长时域优先，pending次tick重算、COMMIT锁定绝对T；名义FIXED全步与已验证same-request收紧显式打开，冻结baseline/native/YAML不改。variant reservation修正原Full-only覆盖域、A-CP36 COM水平映射、A-PRED有效ZOH节点、A-ATT37/38生成常数，A-ATT不借预留重新加入已移除的inner姿态门，外层完整39/42仍独立拒绝。[独立映射证据](CONTACT_VARIANT_RESERVATION_VALIDATION.md)保留原15FAIL，300原请求/22,730 coverage cells重放，153几何Bound但仅143单候选≤50ms，不能替代本共同周期。

TRACKING_ONLY是inner impact/capture成本及terminal24..41消融，仍接受共同外层full42筛选；IMPACT_CAPTURE_ONLY移除tracking objective、保留capture geometry/impact，不是假称移除全部位置安全条件。三个后端中PROPOSED五运动均各18终端采用，再恢复；此共同捕获带数据不能单独推出impact成本有着陆收益。

## 完整实际执行与独立重放

| 后端 | 实际小步 | 终端采用 | 恢复采用/小步 | 恢复退出 | 完整deadline FAIL | 模型域退出 | 预算退出 | diagnostics raw0/raw4/raw2 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| FULL | 175,407 | 360 | 100/960 | 20 | 5 | 15 | 8 | 410/0/0 |
| TRACKING_ONLY | 174,813 | 309 | 98/948 | 18 | 7 | 15 | 8 | 381/6/0 |
| IMPACT_CAPTURE_ONLY | 176,234 | 414 | 119/1148 | 23 | 2 | 15 | 8 | 462/0/0 |

共526,454实际小步、1,083 terminal采用、317恢复采用、10,311已采用候选状态的独立动力学/39/42重放。三臂均3600共同源/723,600节点，合计10,800 source文件与旧封存逐字节相同；Rule/Relative/PIRMPC native/actual/trial合计153文件逐字节相同。独立Python不调用tested solver/native/plant，核对source/COM→B/native float/history/实际RK4/exact ZOH/39/42/控制参考积分/owner及恢复；三次完整重放均exit0。max source2.220e−16、杆臂8.882e−16、native1.788e−7、plant1.421e−12、metrics7.276e−12、reference2.220e−16，均原门。

原normal/native路径49,890负样本每臂保持，terminal拒绝诊断不转称途中硬约束。恢复path39违规按原1e−9门为0，FULL/TRACKING/IMPACT最小path为−2.220e−16/0/.0370569（不称formal严格正），每步连续几何数值下界最小6.118/6.053/7.144mm仍正；不是formal总roundoff或真实执行资格。每臂15碰撞trial未提交，实际足gap始终正，actual_touchdown=false/landing_success=null。成功率、触地冲击、false-safe、反弹及settle仍不可测。

按方法逐臂记录的停止分类、原39/42/四足/接触点p-v-R-omega/smooth J-E-separation终值与极值在RUN的`metrics_all_144_experiments.csv`，完整状态/控制/未采用请求/候选/事件在三个外部raw build的cases。最后停止处指标条件于actual采用命令；不能将不同停止处的差异当touchdown对照。

| 后端与方法 | terminal采用 | 恢复退出 | 完整deadline FAIL | 完整max ms |
|---|---:|---:|---:|---:|
| FULL / A_ATTITUDE | 90 | 5 | 0 | 31.400023 |
| FULL / A_CONTACT | 0 | 0 | 5 | 139.694464 |
| FULL / A_PREDICTION | 90 | 5 | 0 | 43.460928 |
| FULL / A_UNCERTAINTY | 90 | 5 | 0 | 25.608557 |
| FULL / PROPOSED | 90 | 5 | 0 | 28.810420 |
| TRACKING_ONLY / A_ATTITUDE | 54 | 3 | 2 | 118.722493 |
| TRACKING_ONLY / A_CONTACT | 0 | 0 | 5 | 184.502812 |
| TRACKING_ONLY / A_PREDICTION | 75 | 5 | 0 | 38.683179 |
| TRACKING_ONLY / A_UNCERTAINTY | 90 | 5 | 0 | 19.244590 |
| TRACKING_ONLY / PROPOSED | 90 | 5 | 0 | 21.858989 |
| IMPACT_CAPTURE_ONLY / A_ATTITUDE | 90 | 5 | 0 | 45.108283 |
| IMPACT_CAPTURE_ONLY / A_CONTACT | 90 | 5 | 0 | 44.597502 |
| IMPACT_CAPTURE_ONLY / A_PREDICTION | 54 | 3 | 2 | 52.537742 |
| IMPACT_CAPTURE_ONLY / A_UNCERTAINTY | 90 | 5 | 0 | 38.772041 |
| IMPACT_CAPTURE_ONLY / PROPOSED | 90 | 5 | 0 | 44.128277 |

FULL原A-PRED/A-ATT共十个场景不再完整超时，A-CP仍五个失败。TRACKING_ONLY另保留A-ATT两个失败，IMPACT_CAPTURE_ONLY另保留A-PRED两个失败。全部14新完整deadline保留，原一般15/24超时、九raw2和所有更早FAIL不重分类。A-CP原center xyz目标的z=0与足端接触前几何竞争，不能悄改为XY-only；后续cold reserve策略另立协议/数据，不覆盖本组。

## 全部计时边界

完整period从输入直到采用前校验、原controller/owner/native小记录与immutable diagnostic深复制结束，CONTROL_PERIOD与ADOPTION_DEADLINE_REJECTED同周期取max；大JSON任务后导出单列、不计入controller热路径。完整期仍含深复制/小CSV，不以子solver成功替代采用。

| 后端/边界 | count | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| FULL/complete_period_s | 16914 | 0.311633 | 0.191024 | 8.966053 | 139.694464 | 5 |
| FULL/window_api_s | 425 | 10.169826 | 25.505554 | 71.396213 | 136.861637 | 5 |
| FULL/solver_api_s | 410 | 7.828976 | 21.427694 | 54.664444 | 57.397903 | 9 |
| FULL/backend_s | 410 | 7.314563 | 20.643945 | 53.148542 | 56.041837 | 9 |
| TRACKING_ONLY/complete_period_s | 16859 | 0.288860 | 0.192013 | 7.944291 | 184.502812 | 7 |
| TRACKING_ONLY/window_api_s | 370 | 10.608182 | 20.307050 | 127.119027 | 178.928154 | 7 |
| TRACKING_ONLY/solver_api_s | 387 | 7.464542 | 18.006074 | 48.733250 | 53.659443 | 4 |
| TRACKING_ONLY/backend_s | 387 | 6.949114 | 16.953999 | 47.372661 | 52.229247 | 3 |
| IMPACT_CAPTURE_ONLY/complete_period_s | 16990 | 0.342254 | 0.192431 | 9.258603 | 52.537742 | 2 |
| IMPACT_CAPTURE_ONLY/window_api_s | 485 | 10.007335 | 35.149955 | 39.726085 | 51.814318 | 2 |
| IMPACT_CAPTURE_ONLY/solver_api_s | 462 | 8.066980 | 30.408528 | 35.915712 | 44.307497 | 0 |
| IMPACT_CAPTURE_ONLY/backend_s | 462 | 7.533577 | 29.785694 | 34.934900 | 43.418614 | 0 |

三次实际采样串行，无root编译/独立重放，其他agent暂停重积分/大压缩；保存load记录，仍只是该机器有限输入实测，不是WCET。图`common_impact_deadlines_verified.png/svg`按方法展示全部完整超时；`common_impact_trajectories_verified.png/svg`展示COMBINED actual接触点误差、足gap、smooth impulse、39门及推力，包括独立恢复。预触地proxy始终不命名实际impact。

## 数值模块、观测边界和接触后欠缺

另有[原19问题请求资格](TERMINAL_ABLATION_NOMINAL_STEP_VALIDATION.md)：原MERIT九raw2全部复现，新FIXED19/19 full42 ValidatedCandidate、1–2 SQP、最大3.823769ms，324状态/356history/1798曲率事件独立通过。此模块≤50ms不用于撤销本共同14超时；共同三臂raw2=0，但TRACKING_ONLY六raw4合法拒绝保留。

新的995模拟观测episode的99cal/100test/scene、development-only配置选择及联合网格统计另在`build/synthetic_joint_trajectory_uncertainty_20261012`。已实际统计597,995 origin/11,420,598残差，五scene heldout100/100 joint；边界0/.05s位置51.998/57.172mm，仅有限仿真grid资格。现原四足physical terminal gap是[0,.01]m，对称最大余量5mm，宽界不能证明capture，不能减noise/扩gap带救援。real_H0/continuous/execution资格仍空；新guard/consumer拟契约见[仿真联合输入](../reference/CONTACT_SIMULATION_JOINT_INPUT.md)，未声称已接入完整观测控制。

postcapture evaluator新独立模型在开发/独立资格中，原precontact plant不改、gap≤0前仍停止；没有已验收真实命令续段/first-touch window/residual/反弹稳定完整任务。当前禁令完整保留。

## 命令、范围和失败保护

RUN=`build/contact_observed_execution_20261012`。原实际三臂每次2/2 CTest PASS的log/exit保存；随后reference-only CTest因自动FIXTURES_SETUP误重跑生成，三次exit8/NotRun、保护拒绝及被GTest覆写为FAIL的XML保留。没有替换物理数据，原actual XML已被新GTest覆写，因此以首actual原log/exit证明当时PASS，不用后来的XML冒充。改用原独立Python直接读取，三次exit0；所有10800源/153baseline字节检查再次通过。source snapshot初次外部PX4 relative_to口径错误、不存在独立CSV的假设错误也保留，最终CSV仅从独立JSON导出，没有改原输出。

每臂精确编译scope109源/976依赖、连同独立replay源码122份快照、三库及命令/env/exit/log SHA保存；相关mapping模块201 GTest/12 CTest与旧Full refinement4 GTest/2 CTest只归其精确snapshot。后续cold reserve/evaluator开发不得混称当前全树PASS。Git index/HEAD/范围外dirty/冻结源码与所有原FAIL检查及归档SHA在RUN保护/manifest文件，未stage/commit/push或真实运行。[构建入口§33](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。
