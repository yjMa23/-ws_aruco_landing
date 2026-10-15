# 观测均值 nominal-only 消费接口审计

2026-10-13，仅I/O与调用者审计，**尚未实现、未验证、未开放新消费域**。当前统计joint域、球floor、原门和Runtime拒绝保持。完整scope结果另见CONTACT_SIMULATION_JOINT_CONSUMPTION_VALIDATION.md。

## 最小可行边界

必要P-DET/A-WIN/A-NMPC共观测输入消融应明确使用“离线估计均值名义消费”，不能把球置零后标成registered joint continuous，也不能转标known_synthetic=true。最小输入保持原不可变packet：原accepted/H0/H1、mean/完整201点、原四球、stats/qual/derived-proof SHA、canonical exact-odometry域、seq/epoch/age0全部相同；源loader仍先验实际SHA及完整原payload，不能给caller接受零球源的机会。

建议只增加一个明确offline purpose（例如kOfflineObservedNominal），由构造器不可变绑定同源proof。源资格检查复用当前joint source ingest（仍检查原floor和四球），在prepare之后为这个消费目的显式生成名义计算输入；源packet绝不改球，effective计算输入必须带清楚的nominal-only消费标识，不能继续用joint资格标签描述其零预测误差。UAV/执行误差是否保留须先按各消融定义登记，不能默默把所有误差一起清零。

ContactPredictionUseResult至少应可读消费purpose/是否实际使用统计集合；witness也应保存同一消费身份，避免reader只看到原packet的joint标签便误称统计witness。它仍无真实/Runtime/执行概率资格。candidate实例purpose固定、solver/history实例独占；允许新purpose不能使P-FULL的candidate或view接受nominal用途witness，reset也不能改变purpose。

低层新false-known contract目前只证明有限mean节点输入，完整source资格另由guard给出；可复用同21节点数值合同，前提是文档及witness明确它不提供统计证书。若新增另一个contract字符串，它必须是用途区分，而不能成为放宽原unit/time/grid/knownflag/age门的兼容路径。

## 必须同步的实际调用者

| 实际位置 | 最小影响 |
| --- | --- |
| contact_prediction_guard.hpp/.cpp | 新purpose校验；原源身份/floor/H0/H1/age/caps仍拒绝混合；明确输出消费身份与名义计算球，原Known/Runtime不变。 |
| contact_terminal_candidate.hpp/.cpp | immutable purpose及packet_same现有身份；新purpose允许false-known/inverse-exact；必要gap空集仍只用于实际统计集合；witness保存用途且view不得跨用途。 |
| contact_window_task.hpp/.cpp | 现purpose/proof已透传binder和两delay调用；新purpose仍保留全20供应/原budget、pending、owner、全部完整周期计时门。 |
| contact_delay_prefix.hpp/.cpp | 两临时guard及mean identity helper允许新目的；保持源age0/H与实际prefix误差，不自动消除执行误差或扩age。 |
| general_opportunity_input.hpp | 显式允许新purpose、同proof/source门；原strict absolute H与完整供应集合保持。 |
| terminal_synthetic_deck_trajectory validator/history/serializer | 当前有限false-known合同已能保存估计节点；用途身份若不进request，必须由拥有它的immutable实例及witness防跨域，不能以同均值跳过当前warm资格。 |
| observed_common_source/adapter | 返回原未改packet/mean/四球；禁止将zero-radius输出当source。源构造与loader无GT/future actual字段。 |
| contact_common_mission_test.cpp:113,125,349 | observed_source目前只比较kOfflineSimulationJoint，新增purpose必须仍走同观测hook，不能落回known/GT生成；task与general均显式同用途/proof。 |
| observed共同runner/独立evaluator/方法映射 | 方法→用途要明确登记，P-FULL仍joint原球，必要nominal消融共同sensor输入/plant/原5m initial不变；导出effective用途/误差、完整39/42与失败，不把预算/接触前终端当着陆。 |

现所有constructor尾部purpose/proof参数已贯通；无需再加preserve/compat boolean或为未来配置建立抽象。新增输出身份字段比把原packet重标或允许零球进入注册域更容易独立审计。

## 后续实现的先验验收

先写消融理论明确每个方法改变哪些计算误差与窗口/NMPC逻辑，列共享传感器/执行输入及不变项；再固定旧zero-ball拒绝为负对照。新增用途应证明：同源原球完整保留、H0无payload、未知/混合/proof/Runtime仍拒绝、purpose跨view/history失败、P-FULL零变化；实际同观测矩阵分别输出original与effective误差且独立重放。统计joint当前所有accepted源的必要gap空集不能因名义用途实现而重新分类旧FAIL。此审计不提供新资格。
