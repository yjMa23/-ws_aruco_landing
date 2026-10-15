# 已采用控制的单周期终端延迟前缀

2026-10-12，编码前冻结。只处理显式known-synthetic、ideal ZOH thrust/body-rate的离线数值域；不输出命令、不推进plant、不授予COMMIT。原零延迟任务、固定ROLL/冻结HEAVE请求、GN默认/guard OFF、冻结baseline及全部禁令保持。

## 输入、输出与边界

输入是当前时刻Tc的ContactTerminalCandidateInput、已采用控制记录(control，采用绝对时间，epoch，正采用sequence)。坐标local NED/FRD，时间synthetic绝对秒，推力N、角速度rad/s。控制必须逐值等于当前previous_control，采用时间须有限、正且≤Tc、epoch相同；记录是调用方的既有采用事实，模块不产生或证明真实PX4反馈。只支持原21节点0.05s网格的一周期前缀，Ta严格取原node[1]的wire绝对时刻；任意非对齐延迟、持续排队/丢包/执行lag另行实现。

输出为完整前缀数值coverage与可选未来候选输入。前缀采用原previous控制及其原误差球，原dense点0..Ta，用已验证ContactCandidateRollout积分；失败或path不可行不产生未来输入。前缀终端不要求已经进入capture集合；其terminal诊断保留。未来输入的x0及p/v/SO3球来自前缀末端，previous保持旧已采用控制。当前测量没有被未来GT替换。预测packet全部内容、原21 coarse nodes/times、source/evaluation元数据、物理参数和原固定T逐值保留，只将request_time/initial time移到Ta、显式initial_node_index=1，dense使用Ta..T的原后缀，N由T-Ta导出。Ta必须<T，不创建N0。

未来时刻还须按原guard重新检查source freshness/trusted horizon；Tc有效不代表Ta有效。initial generation原样保留，临时guard仅验证数值/时间契约，不替代消费方generation与控制权验收。输入异常、NaN/Inf、未知synthetic身份、时间倒置、缺dense边界、原source不匹配、延迟后过期、路径不可行均返回无future payload；无solver/history/command/plant副作用。

## 数学与数据选择

Tc..Ta有已知held u_old。均值使用原动力学：p_dot=v，v_dot=g e3−T/m R(q)e3，q_dot=0.5 q⊗[0,omega]，按原dense≤0.01s步RK4。误差传播沿原rollout公式，不在Ta重置/缩小p/v/SO3球，每步保留原eta=1e−10及outward算术。原coverage逐cell覆盖39路径约束；只有valid且path_feasible才允许后缀求解。数值域不提供形式化ODE/总roundoff证明或校准概率。

solver有效deck stage k严格取原node[k+1]，k=0..N，固定终端node为node[N+1]。原21节点仍按原TerminalSyntheticDeckTrajectory合同校验，evaluation_time仍为当前Tc，request_time匹配选定node[1]；offset=0保持旧逻辑。offset仅允许0/1，非零要求fixedT并满足offset+N≤20。warm/same-request私有history必须绑定offset，失败仍清history；generated库、时间步、代价、上下界、残差门和1s开发deadline均不改。binder coarse/dense对应、reachability、rollout及reservation必须一致读取该后缀。JSON显式记录非零offset并保存完整原输入；冻结binary schema不能编码offset，必须在创建输出前拒绝，旧binary/零offset JSON保持。

## 预注册验收

1. 原STATIC/TRANSLATION/HEAVE/ROLLPITCH/COMBINED初始input各构造完整50ms前缀及保持同T的N19实际候选，沿原solver/path/terminal门；保留所有失败，不改原输入或阈值。使用已显式授权的reservation/increment策略，默认仍false。此次不执行候选，不称完整带延迟任务。
2. 至少50组当前状态/已采用held control及小误差球输入，独立Python RK4与解析ZOH检查前缀每步均值(原1e−10门)；90位Decimal逐步检查p/v/SO3球严格包络，joint扰动保持球内。source/固定T/选定runtime deck parameters逐值相同，不接受正容差替代身份。
3. 覆盖采用epoch/sequence/control/time异常、source/dense/current时刻不匹配、过期/短H/OOD、N0/非法offset及前缀path不可行；拒绝无future input。检查小球增大不缩小传播球或错误放宽path。
4. 实际warm/cold/reset、same-request revalidation及失败清history；JSON可复现与binary拒绝无输出。原零延迟五场景、原reservation/window、NMPC22/preflight6/固定ROLL/冻结HEAVE和包级纯C++回归保持原门与原失败分类。
5. 独立空目录构建，保存命令、配置、退出、raw日志/requests/results/前缀每步、source/hash/保护清单。真实联合资格EMPTY/H0、实时50ms/WCET、采用反馈/状态机接入、完整非零延迟物理时段及真实接触全部未由此模块qualified。

## 模块落点与下一依赖

新增contact_delay_prefix.hpp/.cpp及独立contact_delay_offline叶target，复用现有contact_terminal_math；修改solver请求选择、binder/reservation读取及离线snapshot，不改在线publisher。构建在[指南§25](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。后续须独立实现pending dispatch/采用receipt、当前Tc与Ta时钟事件分离、超时/失效撤销、首命令连续性及最后已采用hold到固定T的完整协议，才能在授权离线执行模型中验证非零延迟闭环。
