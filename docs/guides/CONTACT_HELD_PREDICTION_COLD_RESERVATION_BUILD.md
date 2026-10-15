# 保持预测冷预留离线复现

先读[合同](../reference/CONTACT_HELD_PREDICTION_COLD_RESERVATION.md)。沿用原C++17/GCC11/Eigen/GTest、acados v0.4.0、三目标库各54原生成文件、Python标准库/NumPy/PyYAML，无新依赖和代码生成。

新RUN `build/contact_held_prediction_cold_reservation_20261015`，实际目录 `/var/tmp/contact_held_prediction_cold_reservation_run_20261015`；脚本从项目根执行。只读前轮 `contact_bounded_common_search_20261015` 的IMPACT archive/manifest/实际恢复记录，逐SHA恢复15个首variant请求/result及相应source；五A-PRED是主输入，其它Center/NoAtt用于原域对照。全部原input snapshot不改，输出存在即拒绝覆盖。

新test-only fixture复用原variant的input构建与完整coverage exporter，显式新header来自原首请求字段与SHA。before原core、after当前core分离空构建与输出；before默认A-PRED flag关闭且Center原flag开启，after只扩A-PRED flag。三个目标库分别实际执行并记录原请求、actual result/witness/cells、seed和完整耗时。独立读者复用既有variant/coverage数学参考，逐输入SHA核对并计算seed公式，不调用测试solver/binary。

共享修改仅helper/Candidate的variant许可与对应注释，原Full/NoAtt/offset1/未预留负例仍拒绝。原Centre同输入回归与guard/window/rollout等相关测试须保持；共享代码变更后按原安全审计重新隔离colcon build/test/test-result，仅执行纯C++目标，不启动ROS节点/launch/飞行。

仅候选验收通过后，在新common配置中将已有cold-gap选择扩至method6，保留全部20端点、两次软预算、.05/.005/30s、33物理、所有误差球和门。三个目标库共同执行与独立评价及完整mean/P95/P99/max/deadline另行交付；不拿before/after候选耗时当完整周期验收。冻结baseline、dirty/index及所有FAIL保护，命令/配置/env/exit/log/SHA、源码/依赖/运行库与全量数据封存并实际恢复核验。空间只回收已验证可恢复的自身重复输出。

首轮完整terminal seed试验保留为after_impact/failed_full_seed；新版本A-PRED只初始化path gap、terminal初始lower=0，Center公式不变。独立seed参考须验证这一明确variant映射；原raw4及内部空区间分析另存，不能覆盖。前后构建与导出代码不得并行编辑，Source/对象需对应同一固定snapshot。

## 当前初始化与执行顺序

上段为保留的中间试验。当前规则见合同末两节：从原输入计算mean法向平移M、各脚原误差尺度D和是否存在超过声明角速度误差球的mean角速度。Center沿原式；保持预测M≤D时沿原式，M>D且有可分辨旋转时仅path，否则该脚初始lower全0。全0时用原solve入口。所有选择均非certifying，实际原硬约束和coverage仍独立检验。

所有命令从`/home/j/ws_aruco_landing`执行，RUN脚本保存原argv、环境、退出码和日志SHA，输出存在即拒绝覆盖：

```sh
python3 build/contact_held_prediction_cold_reservation_20261015/run_translation_fallback_v2_studies.py
python3 build/contact_held_prediction_cold_reservation_20261015/run_common_matrix.py
python3 build/contact_held_prediction_cold_reservation_20261015/run_related_regressions_v2.py
```

复现应使用新RUN/输出目录，不能直接覆盖已封存结果。三个study配置详见`translation_fallback_v2_*_configure_command.json`，共同配置见`common_configure_plan.json`；冻结输入及manifest随study档案保存。固定源码见RUN/source_snapshot；各失败试验的源码与独立读者另存，原before导出源码竞态的provenance限制单列，不把该次wrapper当精确源码关联证据。源码固定后再编译，不在编译期间编辑。

共同任务逐臂执行，完整计时期间不并行编译、压缩或运行其它实验。每臂实际测试后依次做动力学/原约束重放、机会调度核验、冻结baseline和首请求字节比较、全部耗时统计，再封存完整构建/运行库/轨迹/FAIL。每个档案均实际逐文件写入、fsync、重新读取核SHA；只有通过后才回收自身生成的重复cases。逐文件有界恢复不表示全部大数据同时落盘。最终metadata和文档另封存，见RUN/seal_complete.json。

安全包命令由`package_required_tasks.py`保存，仅33个已审计纯C++目标；不运行Python/launch/flight目标，不启动ROS节点。当前study和144组共同任务均为已见开发回归域，独立数学读者不等于未见controller测试；统计校准、真实H0和执行禁令不变。
