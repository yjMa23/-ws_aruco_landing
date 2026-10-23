# 原30s任务策略审计

2026-10-18，RUN=`build/contact_mission_policy_audit_20261018`。从父五条已独立验证的完整任务档案实际提取15个coarse/events/metrics成员，逐SHA匹配；只读原参数、原600tick/30s、原初态/33物理参数及全部失败，不运行新controller或plant。

全部3,000实际周期重核：首次视觉接近约.95–1.05s，五项均MISSION_BUDGET、终端命令0、无首次接触；实际视觉参考最小仍为1.411814–1.739279m。旧接近harness没有一般窗口或NMPC调用，metrics的terminal_commands固定0，因此它的PASS仅属于接近/恢复模块。

| scene | 实际恢复续接 (s) | 续接参考 (m) | 原内核理想到.5m耗时 (s) | 乐观到达 (s) | 下一实际恢复 (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| static | 17.00 | 4.979279 | 12.45 | 29.45 | 25.50 |
| constant | 22.30 | 4.798165 | 12.10 | 34.40 | 25.50 |
| heave | 22.90 | 5.079730 | 12.65 | 35.55 | 25.50 |
| rollpitch | 22.20 | 4.799745 | 12.10 | 34.30 | 25.50 |
| combined | 22.35 | 4.792716 | 12.05 | 34.40 | 25.50 |

原内核使用实际初始化/续接参考，乐观地持续window_open、无跟踪等待，只生成参考，不改变原观测或真实状态。10个case/2,492行序列由Fraction逐IEEE舍入独立逐值相同，另核包含Euler跨阈值的有理时间下界。首次参考的理想到达为13.50–13.60s，也均晚于下一次实际恢复（静态原6.5s，其余10.4–10.5s）。这些是固定参考策略在已记录分段上的条件结论；新的预测/接近策略可能改变分段和参考，不能据此宣布冻结物理约束或原观测不可能。

原下降GTest11项、独立读者边界2项通过；初次测试文件名写错的编译FAIL保留。CSV CRLF导致探针拒绝的实际FAIL及空输出读者FAIL保留，修正探针末尾换行解析后，同原cases、原内核重新运行/独立核验exit0，未改输入或速率。恢复源码另行空目录编译、同cases字节重放及恢复读者复核按索引记录。

本模块不补新预测源、5mm窗口、NMPC、接触或50ms资格，不是完整离线目标验收。下一工作应保留冻结baseline参数，另行定义并验证满足原物理/39/42/Tc/5mm/50ms与30s预算的proposed接近/恢复策略，同时解决联合不确定集；不能把“只换预测器、继续原慢参考”当完整修复。理论、构建及原始命令/退出/log/所有成员/恢复见[证据索引](CONTACT_MISSION_POLICY_AUDIT_EVIDENCE_INDEX.json)与[构建入口](../guides/CONTACT_MISSION_POLICY_REACHABILITY_AUDIT_BUILD.md)。H0，landing_success=null，未开新cal/test/controller/plant，无stage/commit/push。
