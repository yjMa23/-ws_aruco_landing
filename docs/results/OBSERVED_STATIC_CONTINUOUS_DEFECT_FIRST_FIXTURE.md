# 单一缺陷坐标方案首次旧物理fixture：FAIL保留

2026-10-30 16:23:37Z按主任务明确授权运行一次原完整物理fixture。没有运行
plant、Source、求解器或新的完整任务，原完整任务账本仍为三次失败。源码按
`defect_final_local_001/final_checkpoint.json`冻结，70项局部测试已通过；本次
结果不能被这些局部正例覆盖。

原packet完整性与源码SHA均通过，原总存储预算预留1GiB通过。生成实际耗时
8.791646s，保存431段，严格前缀至`1015.0506000000042`；进程真实exit1、
terminated=false。未通过生成，故没有启动第二次完整独立重算。完整部分
证明出生为gzip，852676B，SHA256
`75080f79e5543c53fe9aa7518cc2188f18aa2efa960b4686f8797cc14cce986b`。

全部证据位于原run_root的
`source_numerical_recovery_20261030/renewal_20261030_134951/continuous_defect_fixture_001/`，
包括原packet、预登记、process/exit、完整partial trajectory、result以及后续
仅同一失败区间的`first_blocker_diagnosis.json.gz`。旧001/002/003及本次FAIL
均保留，没有删除、移动或覆盖。

首个阻塞为`ADDITIONAL_GAP_EVENT_NOT_ISOLATED`，在首触后约0.6ms发生。
最大已证状态宽为omega_x的`1.4273940694e-19`，其余状态不超过`1.14869e-20`；
不是原1e-3宽门或先前abs-Jacobian wrapping。

固定最后已证frame，在下一原100us区间单独复算（没有重跑轨迹）得到：

| 足3量 | 原全合法分支有向包含 |
| --- | --- |
| 原Picard物理tube的gap | [-2.75566686e-7, 1.00102179e-6] m |
| 整tube gap_dot | [-0.00504981032, -0.00494703535] m/s |
| 全分支传播端点gap | [1.08046659e-7, 1.18324233e-7] m |
| 原固定模式Taylor端点gap | [1.1238927434997054e-7, 1.1238927434997056e-7] m |

当前active足为[1]，足3的Picard几何投影跨gap，导致新Lipschitz域检查拒绝。
原`core.contact_segment`随后正确返回固定模式
`[NONE,POSITIVE,NONE,NONE]`与`no_earlier_mode_event_proven=true`，没有实际事件。
新hybrid只接受event非空的回退，故把可证明仍未触的情形错拒。

最窄待审补充是与已登记active足closing不变量对称的未触侧域证明：对于已
严格包含真实解的全分支tube，若整段gap_dot<0且已证真实端点gap>0，则任一
真实轨迹的任意段内时刻均有`gap(t)>=gap(h)>0`。中间物理投影可跨零，但
真实解仍在NONE域，可保持原框架续接。证书必须保留并独立重算端点正下界与
整tube负速度上界；任何一项不能证明均fail closed，不修改原RHS、误差、门、
步长、根验收宽或矩阵策略。

本记录写入时冻结源码未改，不自动再跑旧fixture。第四次完整任务继续锁定，
全程包含及完整离线目标均未通过。
