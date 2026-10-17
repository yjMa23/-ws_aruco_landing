# 原previous率与推力slew的必要捕获界验证

2026-10-15，GOAL ACTIVE，完整离线未ACHIEVED。基于HEAD `80afcbc47f4ecd9c800cdb5285de90874e32ef41`；未stage/commit/push，SITL、online、动态真实接触、正式采集和实机禁令保持。没有plant推进、首次接触或着陆成功。

## 新必要排除与边界

原共同约束cost-only协议NoAtt ROLL tick277 attempt1（N7）request SHA `afbb5725a7d4ee4341156745e67ae22dd4c12ef0fc853474d92930c7b53b0ea4`、actual previous及完整原121顺序不变。原raw4不是不可行证据；新共享screen_vertical以原previous率/推力及原slew推导逐步RK4加速度superset，再在末速度限制下求必要LP上界。原几何/数值外扩和全部候选门不变；仅严格正分离才排除。

实际N7位置正分离 `0.05040692121833367m`，完整candidate调用 `0.072131ms`，0backend/witness/命令/plant。原N6必要排除仍成立，现界正分离 `0.10727397215264868m`，不覆盖前轮14.787mm证据。新域只按原率slew限制阶段旋转，非零时间球/域外仍未排除；没有延长可信时域或缩小误差球。证明针对原nominal可接受候选的必要集合，不是全域IEEE/libm形式证明或真实安全概率。

原121有序实际重放：116 Bound、3数值失败、2必要排除；前轮全部116 Bound逐项保持。原20 inner约束消融FAIL文件不改，不能用新cost-only结果冒充修复旧实验。N10/N9/N8仍失败，raw2/4/4；N10最新完整调用1031.066421ms，亦触发原1s离线solver超时，不能称时限合格。

## 实际、独立与回归

- 65/121适用界由70位Decimal独立重建，使用同一request、初始/终点球、previous T/rate误差；required下界、terminal-V上界、reachable上界及分离不利方向均核验。新/原必要排除仅N7/N6。
- 含initial-v变量及非恒定容量的10个有理数LP顶点枚举检查、原10个小LP检查通过。扩大初始p/v/姿态及previous T/rate误差球、所列previous均值个例、非法负/NaN/Inf误差与原N6/N7检查通过；不把改变previous均值当普遍的集合单调性定理。
- 独立完整轨迹/39/42/submitted lower/13,100 coverage cells重放通过，最大误差 `1.2529667077097392e-10`。114完整4N曲率事件最大矩阵误差 `2.842170943040401e-14`；另758仅核标量，未称全矩阵复核。
- 12相关CTest通过，9 C++ targets共201 GTest及3 Python；边界与caller的2 GTest/121界复核另列，不累计成新独立controller cohort。caller在新输出编译和实际检查，旧binary/源码/结果保留。

原raw2的冷初值诊断：100 SQP、QP累计9912次，最后stationarity约4e-13、约束残差0、互补残差.068636。独立逐行乘积定位到stage5 path28，其他行多约.00219867。现有制动初值提前作为首次cold的最小实验，完整121仍116 Bound/4失败/1必要排除，N10约930ms；未解决问题，未采用。terminal_nmpc_solver.cpp已恢复原SHA，原策略和所有门保持。该实验独立封存，不据其C++状态计数外推数学/完整任务资格。下一步需核真实QP/HPIPM状态和约束/对偶来源，不再反复换初值试图掩盖互补残差。

上一轮共同约束报告的“221 GTest”文字误计，原始XML汇总实际201；当前事实源及报告已更正，旧封存文本未修改，更正凭证保留。该更正不改变12 CTest全部通过的原始结果。

## 全部耗时

包括失败；只到完整candidate API，不含上游观测/估计/预测、完整controller/owner/plant或导出，不是WCET。原IMPACT确认周期22.825613ms/297周期0miss属于前轮，当前修订未重跑该完整任务或三臂矩阵。

|范围|n|mean ms|P95 ms|P99 ms|max ms|>50ms|
|---|---:|---:|---:|---:|---:|---:|
|完整candidate API|121|19.102453|23.267790|25.430020|1031.066421|1|
|内部candidate记录|121|19.037475|23.266298|25.321762|1030.976215|1|
|solver累计/请求|119|17.251719|19.168409|21.180758|1030.609474|1|
|backend累计/请求|119|16.673742|18.582178|19.873483|1026.683530|1|
|独立backend尝试|209|9.493662|11.089300|12.178630|1026.683530|1|

初始化记录为63原cold、56合法相邻shift、87同请求validated primal、3既有制动cold fallback；没有使用失败iterate或改变actual previous。Bound全≤50ms不等于全部请求时限通过。

## 复现与存储

RUN `build/contact_causal_capture_initialization_20261015`，理论见[逐步界](../reference/CONTACT_STAGEWISE_CAPTURE_REACHABILITY.md)，[构建](../guides/CONTACT_STAGEWISE_CAPTURE_BUILD.md)及[证据索引](CONTACT_STAGEWISE_CAPTURE_EVIDENCE_INDEX.json)给出源码、实际binary/对象/依赖/库SHA、命令/env/配置/退出码/log及所有数据。

三个runtime档案分别保存未采用初值实验、实际逐步界完整数据、最终caller兼容二进制/数据；metadata独立封存，必须从持久档案实际恢复核SHA。原prepared/archive/metadata restore scratch副本仅在与原持久源逐字节或逐成员SHA核验后回收；原linked frozen cache、FAIL、完整档案、baseline、dirty和暂存计划保持。历史编译对象的同SHA副本在已有四档案实际恢复后去重，索引逐项映射；不能假设旧RAM缓存仍存在。

剩余三项失败及N10超时、当前完整三臂/冻结baseline矩阵、长视觉失效粗传感器恢复、未见controller、非对齐时延/上游完整耗时、真正采用命令的first-touch/rebound/finite-settle均未验收；接触前terminal不称着陆成功。未重跑整包colcon/33-571-604或低层22，旧资格仅按精确源码范围保留。
