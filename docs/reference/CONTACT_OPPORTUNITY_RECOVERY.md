# 多机会、延迟采用与独立恢复的离线合同

编码前冻结。复用 CONTACT_DELAYED_DISPATCH、CONTACT_RECOVERY_SCENES 和原窗口任务，不新增在线控制入口，不改变原阈值、预测源、物理模型或失败输入。

## 输入、假设与输出

输入为原 STATIC / TRANSLATION / HEAVE / ROLLPITCH / COMBINED 五个显式合成场景、原 21 节点/201 点预测源、当前估计状态及四类 0.0001 球、旧实际采用控制和独立姿态参考。全部坐标、单位沿原 NED / FRD / deck 合同，物理时间以原 epoch origin=1000 s 计。声明的 synthetic 可信时域为原 1 s，原年龄门、执行误差 .001 N / .0001 rad/s 和冲击/39 路径/42 终端门不改；这些声明没有真实安全概率含义。

实验明确给定两个非重叠的可尝试时间带 I1=[1000.95,1001.00] s、I2=[1001.90,1001.95] s。枚举当前原 coarse 源中落在时间带且严格 T>T_c 的有限 T；当前节点属于合法源，但不是合法未来终点，必须在调用方枚举时排除，不能让一个已过终点污染整组任务输入。T=T_a 仍提交原 task，由其拒绝没有正控制时段的候选并继续下一 T。这里只给候选集合，不根据 evaluator truth 判定可行，也不替代未来在线机会生成器。原 task/binder 使用预测球、可达性及实际求解证明选择最早可行 T，并按原两次确认迟滞 COMMIT。已过采用时刻的机会不能重新命名或顺延，新的机会使用原新源与 generation。T_c 为规划时刻，T_a=T_c+0.05 s，为原节点1；锁定 T 不变。

输出为完整 clock/cache/source/request/owner/generation 日志、实际独立消费事件、5 ms 连续 plant 步、路径与区间下界、触地前相对状态和冲击代理、native 内核原输出、完整 API 计时及失败记录。task/receipt 失败输出没有命令、evidence、pending 或可执行保留证书；它们没有 plant 副作用。只有独立执行器读取实际已采用缓存推进物理时间。

## 完整时段协议

1. 从 1000 s 原 initial/previous 开始 WAIT/COMMIT。每个未来求解及消费沿原 exact 50 ms pending/独立 receipt 合同；source 时间不能改成采用时间。POSITION 请求/本地接受/独立 BODY_RATE 反馈分开。
2. 在 1000.15 s 成功消费首命令；规划下一条 pending，其旧缓存前缀证书覆盖到 1000.20 s。1000.20 s 的 receipt 故意携带错误 source_sequence，必须 RECOVER、清历史且拒绝新命令。实际估计和 plant 不改变。这是新增的反馈身份故障，不替换原 OOD 冻结失败输入。
3. 仅按用户已授权规则，从 1000.20 到 1000.22 s 重放 1000.15 s 实际采用控制，独立记录 20 ms 空窗、缓存年龄及每步风险。1000.202 s 发出 POSITION 恢复请求，1000.210 s 取得请求后的独立 POSITION 反馈；在 1000.220 s 前不采用 native 恢复输出。
4. 原 native position/rate host 内核、默认 YAML 参数及原 -.38 m 目标保持。由 actual COM 经原杆臂转换得到 PX4 base 状态；desired 姿态是独立 reference，绝不替换 plant actual 姿态。恢复需实际上升至少 .05 m、v_z<0、原路径和几何有效；在原 .8 s 恢复预算内对齐后 ACK，不能用请求或反馈代替恢复完成。
5. ACK 后重新 WAIT，I1 已越过可采用时刻，枚举 I2 并再次两次确认/独立切换/延迟消费。逐步执行到新锁定 T；最后 50 ms 仅可使用已有合格 hold_end=T 的原缓存 tail 证书。到 T task RECOVER，不造 N0 求解或 DONE。

## 负例及验收

### 同输入数值初始化方案（编码前补充）

原 cold 初始策略在五 scene 的 Tc=1001.10/T=1001.90/N15 continuation 请求均返回 raw4/内部QP3；此前 Tc=1001.05 的 N16 donor 是实际通过的同 T 解。原 source、current/prefix state、previous、请求和失败均冻结，不能更换它们。

仅新增显式、默认 false 的 use_delayed_validated_history。其有效域是 offset1 且启用原 margin reservation；原0默认和原50ms默认cold策略不改。启用时不在每个请求前销毁实际已验证 history，交由原 solver 的 warm_eligible 全身份/相邻 .05 s、相邻 N、相邻 sequence、physical/provenance/epoch、previous=donor实际 u0 校验决定是否可移位。N变化时原 backend 本来就重建 capsule/清 dual，初值只将 donor 控制移位并从本请求 x0 重新积分；无资格则按原 cold 初始化。原 guard、约束、容差、最多 refinement 和失败清history保持。它是初始化策略，不提供可行证明；Bound 仍需本次真实 solve+完整球覆盖。

独立验收新增五条被冻结失败请求：先按原 donor 输入实际求解，再提交完整相同的原 N15 请求，检查 whole request JSON 一致、真实 raw0 原门、实际初始化控制是本实例 donor u[1:]、逐节点 RK4、重建 capsule 的 dual 全零。fresh/reset及非相邻控制身份不得偷用 history；原 cold 失败保留、原默认四失败重放仍通过已有策略。完整轨迹不能由 frozen request 重放代替，须继续到原选中 T。

同请求 reservation refinement 的显式 fixed_step_refinement 默认 false。启用仅限存在同请求实际验证history：从原 x0 重积分验证控制、清 dual，采用原 SQP 方向的 alpha=1 更新 `(z,u,dual)_(i+1)=(z,u,dual)_i+Δ_i`；仍使用原 Hessian/curvature guard 与 QP。其余首次、相邻求解及所有默认调用恢复原 MERIT_BACKTRACKING，防止 capsule 选项泄漏。该策略不假设单调 merit 或收敛，不绕过 validation；仅本次 raw0/KKT≤1e-7、路径/terminal/完整球覆盖及50ms门全部通过才输出 witness。独立读取实际 statistics 中有效 alpha=1；保留原 HEAVE29 同输入失败及无效 fresh-capsule 试验，见验证报告。

五个原场景必须完成同一时间轴上的失效、恢复、机会错失、重选及新固定 T 全时段；不截成 3 周期 smoke。各步原 39 路径门≥-1e-8、20 几何区间下界>0，终点原42门≥-1e-8。原独立 RK4/exact/接触/区间/源数值差≤1e-10；独立杆臂差≤1e-12、原 native float 核≤5e-5。原源码、输入和库身份保护；每次原 gate 失败保存原输入、退出、日志，不调阈值。

另测：不给第二时间带时按原 .5 s WAIT 到期 RECOVER；恢复后的 receipt 人工中止立即 ABORT 且不采用新命令；缺请求后 POSITION 反馈时不启用 native、不 ACK，物理只到已授权空窗终点，之后仅软件时间触发原超时 ABORT。后者不得宣称继续飞行 .8 s。

完整规划和 receipt API 仍各受原50ms门；分别报告计时及联合耗时，不把进程调度/日志排除项说成完整实时 WCET。原零延迟、50ms协议、prefix、固定 ROLLPITCH / 冻结 HEAVE / 六场景消融 / warm-cold-reset / failed history 回归继续保留，包括已记录失败。

此实验的 I1 是故障后放弃的候选机会，I2 是触地前终端机会；不报告真实成功率、反弹、稳定性或 window-inside touchdown。真实 U_terminal^qual 仍 EMPTY / H=0。SITL、接管、下降、接触、采集和实机禁令不变。
