# 观测源接触前安全接近的最小合同建议

日期：2026-10-13。仅理论/I/O建议，未编码、未测试、未取得新资格。动机是原20观测共同任务在30s末仍处原Descend，高度参考2.33–2.80m，且原native approach有6952个slew负样本；原冻结baseline及全部FAIL保持。新proposed若实现须独立development合同，不能根据已看五test调门或宣称它们是新独立test。

## 可证范围

最小范围是一段当前合格source上的≤.05s ZOH：从实际UAV measured state/旧cache出发，使用原33physical参数及原四脚几何，生成候选控制、按原硬控制界与原推力/率增量限幅，构造完整左右极限执行tube。现ContactApproachCoverage::evaluate返回valid=true、path_feasible=true只说明该模型/假设下这段39连续路径下界严格满足原约束。terminal_feasible可以且预计为false；不作为接近控制资格，不能由path可行产生COMMIT或接触成功。

原registered位置球每点≥51.99825531284588mm，真实接触四足gap区间[0,.01]m的半宽仅5mm，所以robust capture必要空集保持。目标相对高度.5m只复用原TestHeight量级，不能把它叫触地。安全接近的目标不证明实际能到达：球/布局/控制/时间/OOD拒绝时，保留失败，有限WAIT/RECOVER/ABORT，不扩大H/geometry/slew门、不缩球。

统计解释以原whole-episode联合grid事件及独立derived continuous inclusion为条件；该事件覆盖原模拟分布中的supported origins。全39路径声明还以显式UAV执行tube包含真实模拟执行为条件，当前执行残差没有现实概率资格。不能给real/runtime/execution confidence追加.99标签。启动warmup的H0、后续unsupported与失去新source资格不是已证明的安全接近；不能用新时间戳或旧known-synthetic forecast补齐。首个qualified时刻之前的缓存/初始化行为须另外明确记录，不能在该时刻重置actual状态。

## 输入与输出

输入只取sealed Source::Frame、verified derived proof、同域now/epoch/seq、当前UAV simulated aligned odometry、实际previous control/cache time/adoption sequence、原physical参数。source本体仍四stamp/H/source SHA/原21coarse/201dense，known_synthetic=false；当前合格必须经新typed guard实际Accepted。source不取GT scene、phase或future deck truth。

候选控制可复用原NativePositionRateAdapter，但只对proposed增加独立采用前过滤，不改三baseline实现/参数。投影必须包含控制不确定性保留量；若投到原边界后连续path严格裕量失败，就拒绝，而不是放宽feasibility budget。候选轨迹使用原held-control RK4/相同控制历史构造，与ContactApproachCoverage现endpoint closure≤1e−10一致；whole-UAV motion caps必须实际包住ZOH物理状态/球，不能因声明一个数便合格。

一个.05s计划按原dense .005s网格给十个ContactApproachCell；每个左右端点都用同source/同generation/同now，各execution_anchor_time=now+tau，对应原point_index0..10。控制采用/old cache/hold_sequence与entry_control一致，状态/球连续且无holes。packet真mean/球不重心化、不normalize原q，不把reported omega当q导数。既有continuous source proof使用原逐.05 midpoint Exp节点和每cell局部Exp曲线，运动界(speed,acceleration,omega,alpha)=(2,5,3,1)；材料点曲率复用Coverage公式含omega×r及alpha×r项。

输出是候选/拒绝原因、原39逐cell/path下界、42terminal下界、完整计划与source/control/witness身份；任何拒绝无新command、无direct plant advance。只有path合格且owner/deadline/旧cache采用条件都满足才由独立执行器采用。不能复写旧packet时间来使H0变fresh；持续丢帧只能消费此前明确已验证且未到期的immutable缓存区间，缓存到期没有新合格区间时按原有限退出。若预先保留应急hold/recovery段，其控制/状态/全部cells也须一开始完整获同样路径资格，不可事后填它。

## 未来验收

先在独立development源验证拒绝/可行局部范围：position/orientation球和clock grow单调、invalid/H0/unknown proof不消费、逐point与epoch身份、真实旧cache增量、full50ms API采用后才推进。相同输入必须独立重建十cells、exact ZOH/连续几何及原39/42下界。统计预测源资格与执行模型条件分开报告。

随后预注册新proposed任务/预算/控制规则，在同5m实际初态、同冻结baseline/观测源下运行，保存全部正常/拒绝/有限恢复、native请求与实际过滤采用差异、完整周期耗时。旧五test只能作为已见回归，不能冒称新独立控制器测试；需要新的prospective控制器评价合同。无论最终能否到TestHeight，原capture必要空集与真实H0保持。该建议本身未解决全链实际验收。
