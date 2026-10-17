# 共同约束目标对照与原拒绝机制核验

2026-10-15，GOAL ACTIVE，完整离线未ACHIEVED。基于HEAD `80afcbc47f4ecd9c800cdb5285de90874e32ef41`，不stage/commit/push；全部运行禁令保持。这里只报告ROS-free离线生成模型与冻结输入重放，没有实际plant推进、首次接触或着陆成功。

## 原20项FAIL的真实机制

使用原20请求各次实际terminal z、active-N runtime p、submitted lower，直接调用原TRACKING生成库的h_e，并与独立物理42行逐项比较。原库SHA `43496bb82a597ad639590a3b5ad95630904fe5583bf3dea3b64db29f17bff7bb`。20项原inner均符合0..23物理、24..41恒1的已登记消融；原lower在生成模型内满足，但物理第27行拒绝。原generator及TERMINAL_IMPACT_ABLATION文档明确这一设计，故不能把它描述为缓存错位或生成库bug，也不能把重加约束称为修复旧FAIL。

旧库、原20 FAIL、原actual previous和全部冻结输入保持。新cost-only口径默认OFF：TRACKING仅移除终端cost12..14，不再移除生成约束；FULL/IMPACT成本按旧定义，三臂生成约束相同。runtime Center/NoAtt映射仍按原定义且三臂相同；外物理39/42、KKT、动力学、严格正gap、coverage与50ms不变。

## 实际测试与独立重放

RUN `build/contact_terminal_constraint_consistency_20261015`。原旧generator在共同约束期望下实际FAIL保留；新生成TRACKING、原FULL/IMPACT每臂72点（18原样本×4 flags）值/Jacobian/Hessian/有限差分预检通过。新TRACKING库SHA `3efd995ccd4657b0e1015d3703bf2e7e982aeaf4c2c3a3199b6bdbbe4874d50f`；旧默认18点预检通过，旧scope冒充共同约束预检和错误scope构建均拒绝。canonical generator和数学生成器SHA不变。

新实际队列仍按原121请求顺序执行，121 request字节/actual previous不变。新模型的donor依原匹配门自然产生，不能声称其数值与旧消融相同；不以fresh cold或首请求替代带前缀记录。

|结果|数量|解释|
|---|---:|---|
|Bound|116|含原100正例全部保留、原20输入中的16项；仅属于新cost-only协议|
|必要不可行排除|1|原NoAtt ROLL N6，同原推力slew必要界，0backend/命令|
|数值失败|4|NoAtt ROLL tick276 attempts0/1、tick277 attempts0/1，raw2/4/4/4；未从raw推断物理不可行|

不调用被测solver的独立重放：120项有输出记录及1必要排除分别核验；116 Bound、13,100连续coverage cells、原100正例全部保持，最大独立几何/动力学/coverage误差 `1.2529667077097392e-10`。116个完整4N曲率事件重建最大矩阵误差 `2.842170943040401e-14`；另758事件只核保存的标量，未冒充全矩阵独立验证。成功样本导出副本省略二次诊断矩阵，但全部状态/控制、初末primal、lower、残差、coverage和时间保存；全部失败矩阵完整保存。

原重放脚本错误地要求成功witness内早先raw4历史也满足获准门，已在实际FAIL后修正：所有尝试仍计算并记录原lower差值；所有raw0及最后获准尝试强制原门；非零历史不能是最后获准尝试。一项原cold raw4负值保留，不能删除历史尝试或把失败iterate当初值。

## 全部耗时与失败

计时为candidate完整API，含其screen/solve/coverage；不含上游观测估计预测、controller完整周期/owner/plant/导出，不是WCET。统计包含全部121项，不能只报成功：

|范围|n|mean ms|P95 ms|P99 ms|max ms|>50ms|
|---|---:|---:|---:|---:|---:|---:|
|完整candidate调用|121|17.555407|21.415602|23.805232|929.915134|1|
|内部candidate记录|121|17.488280|21.413627|23.710534|929.844497|1|
|solver累计|120|15.548958|17.227548|19.640416|929.544206|1|
|backend累计|120|14.976333|16.735817|18.702153|925.943080|1|

929.915134ms是新协议NoAtt ROLL tick276 attempt0的raw2实际失败，未满足50ms，必须后续同输入/历史解决。已有IMPACT原确认tick272的22.825613ms及完整297周期0miss属于前轮原实验，本轮未重跑，不能代替新共同矩阵。

12相关CTest在独立新输出目录通过，含9个C++ targets共201 GTest及3个Python重放。新31对象/674依赖/12二进制或静态库/4实际运行库SHA另存。未重跑整包colcon、安全33/571/604或低层22，不把旧资格重复计为本轮测试。

首版按场景误纳14个前缀而计数失败的34个cold样本与121队列、独立读者unpack错误、历史raw4误判、首次回归及压缩ENOSPC均保留，不作验收数据。修正选择器逐项读取原20 raw0失败清单和SHA；最终仅完整121有序队列作为该协议重放。

## 封存与边界

命令argv/env、config、退出码、日志、前后源码、实际二进制/依赖SHA、全部轨迹/FAIL/耗时和恢复凭证见[索引](CONTACT_COMMON_CONSTRAINT_OBJECTIVES_EVIDENCE_INDEX.json)。大数据不在Git；runtime必须从持久档案核SHA并实际恢复，不能假设RAM目录跨重启存在。为腾挪空间，只回收已持久封存并实际写入/fsync/读SHA的自身成功副本，以及新单独封存/恢复的历史编译对象缓存；所有原输入、FAIL、baseline、dirty与暂存计划不变。索引给出恢复成员映射。

本模块解释了旧负结果并建立公平成本口径，未完成三臂完整共同矩阵、4项新数值失败/1超时、长视觉失效恢复、未见controller测试、非对齐时延/上游完整计时或真正采用命令的first-touch/rebound/finite-settle。仿真校准不称真实安全概率；接触前terminal不称着陆成功。

历史编译对象缓存的118份同SHA副本在四个持久档案实际恢复验证后去重，逐项archive/member映射见[恢复表](CONTACT_COMMON_CONSTRAINT_OBJECT_CACHE_RESTORE.json)。未触及输入、结果、FAIL或baseline。
