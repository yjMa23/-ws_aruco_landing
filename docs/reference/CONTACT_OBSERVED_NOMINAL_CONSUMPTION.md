# 同源估计均值的离线名义消费合同

2026-10-13，编码前冻结。本模块为P-DET/A-UQ必要对照提供明确消费用途，不能把统计输入改成零球、known-synthetic或真实安全概率。依据[接口审计](../results/CONTACT_OBSERVED_NOMINAL_INTERFACE_AUDIT.md)。冻结baseline、原source、全部FAIL和原物理/数值/时间门保持。

输入是现有不可变simulation-joint packet及false-known有限21节点请求，mean、201点、原四球、H0/H1、epoch/sequence、age0、caps=(2,5,3,1)、artifact/qualification/derived-proof SHA全部原样。新增构造时固定的offline observed nominal purpose，源接纳复用现joint验证：必须原floor、唯一proof及相同domain，H0、unknown、零球伪标、NaN、stale仍拒绝。Runtime与旧Known不能接纳此用途。

只有guard.prepare成功转换原源后，名义计算输入将四个deck prediction error设为0；源packet本身保持原值。UAV/控制/previous control误差、clock/contact-time误差、whole-motion caps、H及全部39/42门不改变。该对照假定预测均值正确，是一项可被实际执行否证的建模假设，不是统计集合或source真值资格。时域内运动与执行误差仍处理，不能把“去预测误差”扩成“去掉所有误差”。

UseResult和实际witness明确记录consumer purpose与statistical_prediction_set_used；新purpose的candidate/solver/history实例独占，view核本实例purpose，reset不改变用途。完整source packet及原球保留在witness，effective预测误差与source误差分开输出。Full仍使用原球和原必要空集条件，名义用途仅跳过该统计球空集排除，不跳过真实可达性、solve、coverage或控制权验收。

复用已有false-known estimated-node合同；它只验证有限节点，不为名义witness提供概率。NED→deck精确方向与joint一致，constructor proof/source/time验收相同。一般窗口、delay-prefix及观测callback透传同一purpose，不能因新增用途回落Known/GT source；age0未来receipt限制不开放。

验收先保留原zero-ball和Full空集负例，再测试同一原packet的Full/effective nominal差异、原源逐字段不变、UAV/控制/time误差不变、H0/unknown/stale/Runtime拒绝、purpose/view隔离及旧默认行为。实际NMPC输入必须来自封存mean和显式离线当前状态，所有数值FAIL原样保存；没有实际Bound不得声称名义终端通过。独立重算original/effective输入及原39/42，不调用被测guard/solver充当参考。

本模块不改变原20观测任务的approach门或30s预算，不能单独宣称它们已进入terminal。完整共同P-DET/P-FULL矩阵、proposed安全接近、closed-loop残差和physical first-touch另验收。开发协议冻结后使用新的独立controller评价来源，已看五test只能作为回归。真实H0、runtime=false，原运行禁令及no stage/commit/push保持。

追加实际共同回归合同（实现前）：固定原五个已看test源、P-DET method3及同原5m/33物理/native/noise/30s，source和baseline反馈与P-FULL一致；只变消费purpose，不改approach或任何门。预期可能同样预算退出，必须保留完整trajectory/native/source/39-42/结束周期并独立重放，不能用terminal数学fixture代替该执行。其他三冻结baseline及旧P-FULL作为明确旧档案外部比较，实际新run仅五P-DET，不冒充新baseline或新heldout。认证loader及独立读者仅追加精确名义用途入口，原默认Full协议不变。
