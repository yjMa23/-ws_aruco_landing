# 独立恢复控制源的增量约束与原19恢复入口连续复核

2026-10-12。状态：**SLEW_RECOVERY_FROZEN_TARGET_REPLAY_VERIFIED_PENDING_COMMON_TASK**。新 test-only 恢复命令源在原19个合法反馈后入口、原 POSITION 目标序列上，124条实际采用命令/1,213个实际小步连续达到原恢复checkpoint。原42个 native 增量违规完整保存，新实际 path39负样本0。完整共同任务/机会重选/重新COMMIT由主任务另行集成验收，本模块不宣布最终GOAL或着陆成功。

编码前[理论与构建合同](../reference/CONTACT_SLEW_RECOVERY.md)。证据 RUN `build/contact_slew_recovery_20261012`，raw/build/fixture 位于 `/var/tmp/contact_slew_recovery_evidence_20261012`。原 `CONTACT_VALIDATED_REFINEMENT_VALIDATION` 的57个事件/轨迹/native源文件逐一通过其 archive manifest SHA 核对，原19入口、原实际previous、原目标及全部42负样本已冻结到新 `fixture/frozen_recovery_inputs.json`。旧源码/参数/门/失败不改，无 stage/commit/push、ROS/PX4/Gazebo/SITL/在线/实机。

## 根因与实际修复

违规集中于 full五运动和 A-UNC HEAVE：terminal实际20.166–20.252 N在20ms原授权保持后切换到native首请求15.851–15.875 N，跳变超过原3N。所有42负样本位于这些首30ms实际恢复段；其余13原恢复入口无该首命令违规。

新增无状态 `slew_recovery_control(actual_previous,native_requested,next_hold_s,recovery_feedback_confirmed)`，只将独立新命令投影到原绝对界与实际previous增量界交集。原native请求保持并分别记录；首30ms采用原50ms增量的0.6倍（1.8N/.09radps），后50ms3N/.15radps，原约束更严格且绝对界不变。非法previous/请求/dt/未确认feedback返回nullopt，无命令/owner/plant副作用。新控制源明确为RECOVERY_GOVERNOR，不重分类原native FAIL。

## 空目录构建、连续执行和独立重放

独立 Debug 首轮3/3 GTest通过，随后按最终源码在空目录 Release 严格执行专用CMake构建及测试：3/3 GTest、2/2专用CTest通过。19段从原实际POSITION反馈后的实际入口出发，每周期使用新实际COM/previous转B，重算原native请求，采用新governor命令并持续积分；没有使用原后继状态代替新轨迹。目标序列保持原记录，因果全任务target/owner闭环不在本域资格结论内。

| 验证量 | 实际结果 |
|---|---:|
| 完整到原恢复checkpoint | 19/19 |
| 实际governor命令/积分小步 | 124/1,213 |
| 实际path39最小/负样本 | .0322967901623 / 0 |
| 连续几何20维数值下界最小 | .00607060390006 m |
| fault到原上升≥.05m且vz<0最长 | .4 s ≤原.8 s |
| 独立native float误差 | 9.41157342e−7 ≤原5e−5 |
| 独立COM→B/投影误差 | 5.5511e−17 / 1.3878e−17 |
| 独立RK4/解析ZOH误差 | 2.2204e−16 / 4.4409e−16 ≤原1e−10 |
| 独立全部39/42 metrics/interval误差 | 2.8422e−14 / 4.4409e−16 ≤原1e−10 |

独立Python仅复用独立数学reference，不调用tested binary/native/solver。39/42、COM杆臂、物理33、原native float精度及ZOH数值门不变。实际gap均正、actual_touchdown=false、landing_success=null，impact量仍为接触前代理。

恢复命令模块边界包括COM→B、原native、governor和小CSV记录：124次mean12.6509µs/P95 13.8977µs/max22.359µs、0次>50ms；plant/大型轨迹记录在外。该边界不含完整task/owner/window，不能替代主runner完整周期、WCET或真实时延验收。

## 原失败和回归

原native相关回归实际执行：C++普通测试和独立float参考通过；独立ideal-double参考仍FAIL（334请求、max2.314115334e−4>原5e−5），完整本目标5个CTest为4PASS/1原FAIL、exit8。不删原失败，不修改其输入/预期/门，不将回归通过重复计成新独立实验数据。

开发期新独立oracle曾误用绝对double时钟字节exact（原合同允许1e−10），又按左端点排除小于时钟容差的最后微小子区间，造成后继控制分组错误；源码/日志/退出码已保存，按原clock容差和实际b边界修正oracle，已记录实际轨迹未改。一次尝试重新调CTest fixture触发证据重复输出拒绝并依赖NotRun，退出8同样保存；最终Release从新空目录一次运行，未覆盖初轮FAIL。

源码、编译依赖、PX4来源、原源SHA和新raw归档成员SHA见RUN清单；Git index/HEAD由主任务整体保护，新专用模块未进行Git写操作。完整共同任务、WAIT重选/再COMMIT、一般执行lag、校准/独立测试分离、真正接触/冲击/反弹/settle及完整阶段验收仍须主任务完成，真实H=0，原全部运行禁令保持，GOAL active。
