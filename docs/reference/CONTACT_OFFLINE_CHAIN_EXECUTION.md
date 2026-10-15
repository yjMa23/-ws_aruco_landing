# 显式离线求解策略与连续恢复的共同执行验收

2026-10-12，主共同任务接入前登记。仅 ROS-free synthetic development；保留原 48 输入、全部旧 FAIL 和冻结 Rule/Relative/PIRMPC。输入/物理/机会带/100 次迭代/KKT/39 路径与 42 终端门/50 ms 完整周期/30 s 预算均不修改。

## I/O、假设与边界

输入仍为同一 immutable forecast、当前独立 plant 反馈和最后实际采用控制。显式默认 OFF 的 `CONTACT_COMMON_FIXED_STEP_NOMINAL` 仅传递已登记 nominal SQP 步长策略；默认 OFF 的 `CONTACT_COMMON_SLEW_RECOVERY` 仅在 proposed 方法处于 RECOVER 且 post-request POSITION feedback 已确认后生成新 `RECOVERY_GOVERNOR` 控制。它们不修改节点、YAML、冻结 native 或基线。

恢复输入是 actual previous、未经修改的 native requested、下一段真实 hold 时长与独立反馈确认。恢复输出是独立新控制源，原 native requested 逐行保存作负对照。首 30 ms 控制增量按原 50 ms 门线性缩为 1.8 N / 0.09 rad/s，后 50 ms 保留 3 N / 0.15 rad/s；绝对控制门仍为原门。该投影只保证命令增量，不能推导路径、上升、碰撞或恢复成功，必须由实际连续执行独立评价。

独立控制 reference 保留切换前真实来源，随后按实际 governor body-rate 积分；native desired quaternion 只作为原请求诊断，不替换 governor reference。失败返回无新命令，不直接推进 plant。原 20 ms 切换空窗仍只重放真实旧 cache，原反馈/恢复 checkpoint/0.8 s 超时门保持。

## 实现范围与验收

只接入共同 offline runner、独立 Python evaluator、两个默认 OFF 的构建开关。求解策略与恢复函数分别先经过自己的同输入模块验收，再实际运行全 8×6 共同任务。开发输出、原失败与新输出分别存储，不覆盖历史。

验收为：3,600 原共同源字节一致；三冻结基线请求/控制/轨迹字节一致；六原失败请求独立保留；全部采用符合身份/owner/完整耗时门；新恢复首/连续命令增量和实际 39 路径全量统计；实际 plant/COM→B/native float/39/42/控制 reference 独立重放通过原误差门。若新策略使后续反馈不同，记录实际新轨迹，不能以新输入替换原失败。完整耗时统计合并 CONTROL_PERIOD 与 ADOPTION_DEADLINE_REJECTED，同周期取最大值，不遗漏早退出。

完整 trajectory、误差、约束、原 native 请求、采用控制、失败分类及四层耗时保存在新 RUN。实际模型只覆盖接触前，gap≤0 的 trial 不提交；不宣称 touchdown、impact、rebound、settle 或着陆成功。一般窗口、上游观测/估计、独立 impact-only/tracking-only 消融和真实执行资格仍需各自证据，不能靠本接入宣布 GOAL 达成。

SITL、在线接管、动态接触、正式采集和实机禁令保持；不 stage/commit/push。GT 仍只在显式 offline input、传感器仿真及独立评价出现。

## 一般机会的完整共同任务实验

独立默认 OFF 的 `CONTACT_COMMON_GENERATE_OPPORTUNITIES` 使用已登记的 `CONTACT_GENERAL_OPPORTUNITY_INPUT`，从同一原 forecast 生成全部合法 endpoint，而非只供应原固定 T。每 tick 保存 offered_times 与实际 selected_time；首次按原时间序实际搜索，后继优先重算仍有效 pending，COMMIT 后保持原绝对 T。所有 endpoint 的不可达、求解、coverage 和完整 50 ms 超时照实记录，不缩减候选集来删除失败输入。共同源、执行器、冻结基线、预算和门限不变，此独立实验后续轨迹可因真实采用而变化。

独立 evaluator 逐份验证实际 request 的 T 属于该 tick 原 source 的精确未来 coarse endpoint、原 H 覆盖及 candidate 终点，并重放实际采用/恢复。指标仍为 precontact；合法 endpoint 不直接计 feasible/missed opportunity，失败 API 零新命令/零直接 plant 推进。带噪观测实验若校准未资格化，则仍在 guard 拒绝；该 known-synthetic 任务不能替代带噪端到端验收。
