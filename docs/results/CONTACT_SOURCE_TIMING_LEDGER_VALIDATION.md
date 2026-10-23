# 冻结预测源完整耗时账本验证

后续接线增补：2026-10-18：新g=.005源的独立offline joint tuple已登记。原Producer的H0/均值/支持门不改；新派生Packet仅在原age0支持集合及全200个5ms cell运动门通过时为条件H1。两套实际完整3005 development帧保持原coarse/dense/meta/summary四文件逐字节同一，1997起点/401397派生点经共享guard接纳，独立SciPy/原201球逐点核验max差8.881784197001252e−16；其余H0不补值。原共享guard在新tuple同一Packet上退出1已保留，登记后两构建各5项通过，原Packet二进制/身份JSON逐字节同一。旧源/guard/trajectory/rollout/candidate/window/Producer相关105项、全新Release工作区3包build/test/result共791项通过。完整源码757成员、两份输出各7成员已封存并实际恢复，从恢复读者重放一致；只回收自身已验证重复export缓存，旧证据/FAIL/baseline不动。

这只交付源资格与共享forecast接线；Runtime/ObservedNominal/Known重标/非age0/非对齐和执行资格继续拒绝，所有旧tuple/floor、39/42、5mm、50ms、Tc与运行禁令保持。单元窗口20次仍为原ROBUST_GAP_NECESSARY_SET_EMPTY，无命令或solver诊断；固定新球最小41.575mm>5mm，不称完整任务或着陆成功。原30秒任务的两次视觉失效触发5m粗恢复符合原合同，本轮没有改其恢复高度/门或延长旧预算。完整观测→owner/NMPC→接触、5mm可行性、未见controller/非对齐/像素上游/公平contact仍待完成，GOAL ACTIVE、landing_success=null。

下文原H0/未登记措辞指原Producer与当时捕获；新的派生offline tuple以SYSTEM14.79为准，旧统计源/数据/资格记录不改。
2026-10-18最新完成：g=.005固定495校准与500独立预测测试及两个全量原始误差审计均结束；五scene各100/100 joint inside、全部支持门通过，统计FAIL=0。artifact da020f2b…5dc67a未改，test index SHA e5f96d2e9870e68174ac86e597b27d9db83b9a05c6cb5658a27ed809e988d692。313例四进程完成后，同一原驱动恢复并按原seed顺序汇总全部500；原监督继续完成raw500和结果封存/实际恢复。原handle4476、36447均已终止，不再poll/重启。完整耗时账本实际读取995病例两构建的1195990帧成本，逐项与原receipt一致，按串行前缀/四并行/串行续接分组；源码和两账本封存/实际恢复，并由恢复读者重新核SHA/全部统计与超时身份通过。该统计只适用于canonical exact-odometry、有限episode/201格/原支持集合；不是未见controller、真实安全概率、完整上游或WCET。Producer仍H0/未登记，5ms连续条件数学不自动给H1；新球最小41.575mm仍超过原5mm必要半径。完整观测→一般窗口→四态→NMPC→接触、未见controller/非对齐/完整上游/公平contact仍未闭合，GOAL ACTIVE、landing_success=null；全部原门/FAIL/GT及运行禁令保持，无stage/commit/push。

实现前已保存I/O、假设与构建说明；4项新解析保护与恢复读者的4项通过。每个原literal整档/raw tar SHA和选取成员SHA均核对，所有601行原时刻顺序与4段成本检查通过；每例统计与原receipt逐值相同。所有原过程成本和原wrapper elapsed/log/退出身份保留。四进程后保留例1610100087为同一原驱动执行，没有替换/丢弃FAIL。

以下为through-cost-record，完整四段/各scene统计及全部超时身份在summary.json/outliers.json；串行表示cohort并发1，后台负载未受控，四进程时同机还有开发构建/重放，不能称独占资源或串行基准。

| role | 资源组/构建 | 帧数 | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---|---:|---:|---:|---:|---:|---:|
| calibration | cohort_serial/ALL_SCENES/primary | 297495 | 0.263726 | 0.307037 | 0.452587 | 0.781912 | 0 |
| calibration | cohort_serial/ALL_SCENES/secondary | 297495 | 0.262972 | 0.304730 | 0.431020 | 0.769743 | 0 |
| test | cohort_serial_prefix/ALL_SCENES/primary | 111786 | 0.264617 | 0.310642 | 0.445652 | 0.724085 | 0 |
| test | cohort_serial_prefix/ALL_SCENES/secondary | 111786 | 0.264481 | 0.308715 | 0.466232 | 0.711928 | 0 |
| test | cohort_serial_after_parallel/ALL_SCENES/primary | 601 | 0.260426 | 0.298893 | 0.324042 | 0.448023 | 0 |
| test | cohort_serial_after_parallel/ALL_SCENES/secondary | 601 | 0.259267 | 0.293363 | 0.314586 | 0.449663 | 0 |
| test | cohort_parallel_4/ALL_SCENES/primary | 188113 | 0.272248 | 0.355735 | 0.509074 | 1.849507 | 0 |
| test | cohort_parallel_4/ALL_SCENES/secondary | 188113 | 0.270320 | 0.337754 | 0.481439 | 1.122321 | 0 |

以下成本单位秒、每例包含601帧；不适用单帧50ms门，也不能用除以601的平均值充最坏周期。传感器生成、两Producer的wall/user/system等全部独立样本同样保留在episode_costs.json。

| role | 资源组 | 病例数 | wrapper mean/P95/P99/max s | 评价 mean s | 压缩恢复 mean s | 恢复重放 mean s |
|---|---|---:|---|---:|---:|---:|
| calibration | cohort_serial/ALL_SCENES | 495 | 24.777500 / 25.636280 / 26.190500 / 26.510643 | 12.155292 | 5.972897 | 6.074329 |
| test | cohort_serial_prefix/ALL_SCENES | 186 | 24.790728 / 25.529091 / 26.388280 / 26.550458 | 12.102574 | 6.018641 | 6.084412 |
| test | cohort_serial_after_parallel/ALL_SCENES | 1 | 24.894048 / 24.894048 / 24.894048 / 24.894048 | 12.164166 | 5.974615 | 6.187528 |
| test | cohort_parallel_4/ALL_SCENES | 313 | 27.083521 / 28.381813 / 61.271795 / 70.403728 | 12.642973 | 7.428386 | 6.393787 |

每份压缩帧账本保存全部原binary64成本与每chunk身份/SHA，读回重新核原receipt、全分位数和全部超时身份；随后两账本实际完整恢复，再从恢复源码verify-only重复核对。这里是既有已实际恢复995病例的literal内存解码，没有再次逐病例落盘或重运行控制器。

Source/帧计时仍不含像素生成/检测、完整owner/controller/NMPC/plant、真实采用与逐帧fsync；原输出/控制deadline FAIL继续保留，不因本批统计变绿。没有再跑全工作区colcon，原ENOSPC拒绝保持。新源H0/未登记；完整离线GOAL ACTIVE。

完整SHA/命令/退出/log/原FAIL和恢复凭证见[证据索引](CONTACT_SOURCE_TIMING_LEDGER_EVIDENCE_INDEX.json)。
