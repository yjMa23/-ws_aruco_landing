# 原完整物理fixture：连续包含及原尾段复合通过

2026-10-30 17:51:06Z，同一原packet的002复验真实退出0，terminated=false。
它只运行旧完整物理fixture的数学验证，没有运行plant、Source、求解器或
新的observed完整任务；原完整任务账本仍为三次失败。001的真实失败及其
精确未触侧域实现缺口完整保留，不改写为成功。

002在72项局部测试、独立数学审查、源码SHA冻结与原存储预算核对后，由
主任务明确授权一次完整生成和一次保存候选独立重算。连续reader SHA为
`e6d5f825cd5107868f4ffebc4466aec51bc4a9aaefa757494ba15f918ea77eec`，
同一进程结束时全部checkpoint源码及精确fixture SHA保持不变。

适用域严格限于原固定实际ZOH命令、原冻结合成点初值及其明确归一化语义的
原13D模型轨迹。`source_uncertainty_set_included=false`，没有证明整个Source
误差集合上的闭环反馈重执行，`feedback_reexecution_proven=false`。原Source
误差集合及鲁棒NMPC门均保持，但必须在将来同一次新case分别完整核验。

## 实际结果

- 完整生成2173.810982s；完整独立重算与原能量复合后总4436.257337s。
- 5447段覆盖原311个实际命令hold：424解析自由段、1首触桥、5008缺陷坐标段、
  7原Taylor事件前段和7后续真实gap桥。起点/终点、全部相邻时间包含及hold
  覆盖核对均通过，固定终点为原1015.55。
- 原全部物理门、112bit/8阶规则、100us上限、根验收宽1e-11、事件时间误差
  传播及原初态归一化语义不变。内部1e-20根目标不是放宽后的验收门。
- 全程最大端点分量包络宽为omega_y的`1.113989208058489e-14`，其余均更小；
  原宽门1e-3保持不变。物理tube宽另行统计，包含真实段内运动，不能混作
  初值/数值不确定性宽。
- 原最后101宏步初值集合包含成立，所需状态半径约`3.35718e-11`，因此保留
  原更大球`2e-9`及原clock`1e-10`，没有缩小显式集合。原能量reader实际返回
  `CONDITIONAL_CONTINUOUS_ODE_DWELL_CERTIFIED`，完整连续驻留复合通过。

## 持久证据

原run_root内
`source_numerical_recovery_20261030/renewal_20261030_134951/continuous_defect_fixture_002/`
保留packet/preregistration/execution authorization、process/exit、完整过程log、
完整无损trajectory、原tail packet、独立dwell result、最终result与sealed_statistics。

完整proof为305920822B gzip，存储SHA256
`b917bb50450635a405ce72ba30f43a487c951ff6c5e1e65193ea7f89f9e080b3`；解压后
规范内部proof SHA为
`e75da40bb27db5a18d0bec77d9458b8619550488cfc003e4e1f56d269ac00ca9`。
实际文件大小/SHA、内部规范digest、原packet identity与独立重算引用digest
均已逐项核对。全部base64 payload累计389900156B，未超过固定512MiB资源门。

最终统计文件SHA为
`ee74d4dfc35288f71ff9608097f7dce99a87c4d131fab52d55726ba06e621bc9`。
原001失败、旧box策略001/002/003及全部原能量固定false证书均未改动。

此结果证明新独立内核对原完整物理fixture能闭合，不授任何新的observed
case资格；仍需同一次新case完整Source、NMPC、实际控制、物理、连续驻留与
独立strict证据合取。`full_offline_goal_pass`继续为false。

截至本报告封口，新任务仍受原8GiB聚合cap与2026-10-30 19:49:51.071302Z
总截止约束。主任务的12GiB/新预检起6h请求尚待用户答复，本报告没有调整
任何cap或截止，也没有创建或启动新任务，唯一第四次机会仍保留。
