# 共同约束三组成本的完整离线任务矩阵

2026-10-15，编码前I/O、假设、构建与验收合同。总目标保持“预测不确定性感知的接触可行窗口＋接触点相对状态冲击约束终端NMPC”，完整离线未ACHIEVED，所有运行禁令/GT边界、原FAIL/baseline/dirty/sole staged计划保持，不stage/commit/push。

## 实验定义与输入输出

三组为FULL、TRACKING_ONLY、IMPACT_CAPTURE_ONLY，沿TERMINAL_COMMON_CONSTRAINT_OBJECTIVES同一path39/terminal42，仅既有成本residual分量变化；同样runtime Center/NoAtt映射及物理外42。复用已资格化72点/四variant预检，实际库SHA必须匹配common preflight，旧inner约束消融不覆盖。每组原6场景×8方法=48完整任务，三组合计144；原600个50ms源/场景、初始5m、独立执行模型、冻结三基线、20机会、两次搜索预算/50ms、当前共享数值与必要界、所有物理/误差/门保持。已见开发回归不算未见controller或真实安全概率。

输出必须含每个任务全连续状态/实际采用控制、误差/39/42/strict gap/终端接触前指标、WAIT/COMMIT/RECOVER/ABORT与全部机会分类、每次真实request/actual previous/实际有序history、initial/final primal/dual/runtime参数/lower/原始残差和所有耗时样本；统计mean/P95/P99/max/deadline，失败按实际语义保留，不以raw0、恢复退出或接触前terminal称着陆成功。所有完整控制周期仍按既有controller边界，不含上游/plant/末尾导出，必须明确此限制。

## 仅改变末尾证据导出副本

共用现有deferred immutable trace捕获。新增默认OFF的test-only COMPACT_SUCCESS_EXPORT，要求DEFER_TRACE_EXPORT；只在任务退出、已记录状态/owner/generation后处理导出副本，不写solver、private witness、执行器、输入或计时样本。每条记录携带真实ContactTerminalEvaluation是否Bound，不能用raw0或diagnostics无candidate判断成功。所有外门/覆盖/数值失败保留全矩阵；Bound中任何早期非零backend尝试也保留全矩阵。仅Bound且raw0的attempt可省略重复cached_linearization和曲率H/A/B/reduced大矩阵，保留全部initial/final轨迹/dual/lower/参数、实际选项、标量谱/rho/判定/统计。首个真实solver trace、指定原IMPACT tick272等保留全矩阵；每条retention标明真实资格与完整矩阵范围，独立读者不能把标量检查冒充全矩阵重建。

单元验证必须包含raw0却外拒绝、非零早期attempt后成功、完整失败不变、成功副本矩阵裁剪且原对象/其余字段不变；原capture深复制契约保持。完整与compact原确认任务对照核对600 source、所有request/actual previous、实际control/native/steps/accepted candidate及保留字段逐项同一，计时分别保留，不择快。所有原FAIL与完整dense资格档案继续保留。

## 构建及验收

依赖沿原GCC11/CMake3.22/C++17/Eigen/GTest/Python标准库/NumPy/PyYAML、pinned acados43354449192aa51557abda37d1bc17d907077354、原HPIPM/BLASFEO。不新增库/模型/solver策略。入口test/contact_common_mission_offline，参数继承前RUN mission_configure_args.json，换新空-B、对应三库和COMMON_CONSTRAINT_PREFLIGHT；当前预检pass/common_terminal_constraints/library SHA不符须构建前拒绝。模型数学仍在原资格scope，任务所有control/physics门逐项独立重放。

1. 先封存仅自身历史contact_*的派生.o/.a缓存，排除baseline/frozen及当前构建、不修改source/inputs/binaries/results/FAIL；持久HOME档案fsync后逐成员在RAM实际写出/fsync/重读SHA，再保存原path/archive/member映射才回收。只是存储准备，不算完整矩阵交付。
2. 默认导出、compact单元/原完整确认对照、错配置/错预检拒绝通过后，源码冻结再逐组三种新空Release构建。实际任务期间不并行构建/压缩/其它实验。数据在新的用户RAM目录，每次完整48任务后独立检查，再持久封存并实际恢复核SHA后才能回收自身重复cases。不能只运行单个首请求或挑成功任务。
3. 每组运行原完整CommonContactMission，独立重建全部3600源/723600点、48任务实际连续执行与物理约束/误差/native/机会/owner、全部耗时与每类失败；dense范围额外独立4N谱，compact范围明确只核标量，不伪称全部事件全矩阵。三组输入/冻结baseline/执行模型必须共同同一；因成本不同产生的真实轨迹/previous/donor自然变化如实保留，不把单项原失败队列同一错误外推成全任务逐位同一。
4. 三组统计/失败/原冻结输入回归、现有period recorder及相关配置/导出回归后，完成ROOT/package README、OPERATIONS、SYSTEM/NEXT/handoff同步。全部命令/env/cwd、退出码/log、源码/实际binary/对象/依赖/库、完整数据与恢复收据逐SHA索引。持久空间或数据不完整时保持GOAL ACTIVE，不宣称144交付或ACHIEVED。

RUN build/contact_common_weight_matrix_20261015。/run/user/1000下独立RAM目录仅运行时使用，不假设跨重启；最终档案必须HOME持久fsync并实际恢复。档案压缩前确认空间与最大成员余量；记录空/部分文件与失败，不覆盖旧失败。观测长失效粗恢复/连续续接、未见controller、非对齐时延/含上游耗时、真正采用命令first-touch/rebound/finite-settle仍是完整目标独立必需项。

## 首次完整/compact对照的实际FAIL与最小修正合同

首次dense在tick271原采用门50.335110ms被拒绝、完整period50.628258ms，compact本次48.975073ms；不能认定对照通过，也不能从两个运行择快。原request SHA 07b5946e0809a8f445292fed6b2f0e466191465743d71c1fbebeff6a0b6be5d0、失败原binary/完整result/全部输入与实际previous均保留。已核至失败前所有steps/native为另一组逐字相同前缀，所有真实attempt除计时逐值同一。

公共任务返回的diagnostics已是独占深复制，而共同执行测试又在原采用前复制全矩阵到captured；该副本仅用于末尾导出，后续控制分支不读它。修正仅将这个独占返回值的diagnostics移动到captured并清空已消费optional；binder、witness、solver、request/previous、全部矩阵内容与计时边界均不改。验收增加移动所有权的完整导出逐字段对照及保持其它控制字段/候选不变，然后重新构建二进制、在新空目录运行原完整确认任务。新的实际FAIL仍须完整保留，绝不修改50ms门。实际执行异常任务所有trace也保留完整矩阵。

存储执行补充：自身历史.o/.a及重复ELF二进制按原路径→去重payload SHA封存，所有成员实际写出/fsync/重读后才回收派生副本，不动源码/原始baseline/历史FAIL。各臂完整steps始终保存在HOME持久档案，独立物理重放、period审计、retention及51份原始baseline实际字节比较均完成且逐成员实际恢复后，才回收本次运行RAM中的大steps重复副本；所有源/request、求解FAIL矩阵、events/summary继续原位保留。索引必须给出archive/member映射，不能把RAM路径存在性冒充持久交付。

独立读者补充验收：复用既有variant参考的RK4与point.nominal/variant_terminal，对每份实际accepted witness的完整增广轨迹、path39、terminal42及最后真实lower逐节点重算，保持既有独立比较1e-8数值预算；各实际solver attempt读取qp_conditional_prediction_correction必须为0。只核名义节点，不冒充完整鲁棒单元、所有候选KKT或未见controller资格；实际执行的完整39/42/接触前几何继续由原common物理读者负责。诊断/失败attempt不晋升witness。

追加恢复回归的原第一次完整9场景因RAM导出ENOSPC而6/9、整体CTest8；三类search budget仍3/3。原空/部分文件和所有日志作为失败快照完整持久封存，逐成员实际恢复后仅回收该RAM副本，再在新空目录、同一二进制/同9场景顺序重测；不得把I/O失败称控制通过。为保证空间，已核验三臂成功导出副本可回收，全部FAIL attempt仍原位；三组source只有在全部实际运行与独立核SHA结束后，才将相同源payload作硬链接去重，所有路径与内容不变。它们均为不可修改的冻结输入；任何新实验须新目录，不能原位修改共享源。完整输入/结果/轨迹仍以各自独立持久档案为事实。

恢复读者按显式实际构建协议验证：旧默认仅在恢复后启用两次预算，保持原行为；新增默认false的bounded-search-from-start读取器选择必须绑定实际CMakeCache BOUNDED_SEARCH=ON，逐周期同样验证2次预算、完整20端点、真实旋转offset与过期端点。当前相关构建从首次搜索即开启两次预算，不能误用旧默认0的断言。原I/O失败scene2的native/steps还可能只保留未flush的精确字节前缀；必须以原无summary/实际I/O异常及新完整流startswith逐项证实，不能把任意数值不同放宽为近似。旧部分流原件始终完整保留。

retention元数据的outer_bound只表示本记录已显式取得Bound裁剪资格，false也包括pending/receipt未标记的保守保留，不能作为控制拒绝分类；execution_failed是“stop不在原RECOVERED_NO_TOUCHDOWN/BUDGET_EXPIRED白名单”的保守禁止裁剪标志，额外TWO_CAPTURES/故障tag也会为true。任务成败只按实际stop、PLAN/owner与独立重放判定。完整数据均入持久档案；后续只回收实际恢复核验后的自身steps/显式Bound且所有attempt raw0的重复副本，保留所有数值FAIL与请求原位。
