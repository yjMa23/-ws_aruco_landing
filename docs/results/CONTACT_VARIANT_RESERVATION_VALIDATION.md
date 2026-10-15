# 原请求消融预留兼容验收

2026-10-12。对应编码前理论 `docs/reference/CONTACT_VARIANT_RESERVATION.md`。RUN：`build/contact_variant_reservation_20261012`；所有新raw/build位于 `/var/tmp/contact_variant_reservation_evidence_20261012`。仅ROS-free、known-synthetic、ideal thrust/body-rate离线；real_H=0，joint资格EMPTY，原运行禁令保持。当前结论是**变体数学兼容已验证，A-CP实时与完整共同执行待验收，离线阶段未ACHIEVED**。

## 根因与实际修复

原 `build/contact_offline_chain_20261012` 封存longest500请求/15组20端点保持；原15完整周期超时不重分类。rollout的合法负coverage原本保留plan且valid=true；实际矛盾在 `ContactCandidateReservation::advance` 的Full-only条件：三消融可真实solve/rollout，却不能使用同请求预留。STATIC A-PRED和Full数学相同，仅variant标签使前者失去预留资格。

修改仅在reservation .hpp/.cpp及solver .hpp/.cpp：移除Full-only资格条件；共享原generated terminal42映射，A-CP仅36为COM水平误差，A-ATT仅37/38为常数1；A-PRED名义扣量使用原初始held节点。reserved再验证采用相同生成映射。A-ATT两个被移除的终端约束保持原输入lower（正常零），没有重新塞回真实姿态约束。独立外门始终检查完整当前forecast下真实contact-point的39/42；原eta=1e-7、最多4次预留、误差球、raw/KKT/支持间隙门及生成库全部保持。原中心点xyz成本也保持。

## 原FAIL、实际求解与独立重放

修复前新空original构建使用原15首请求，严格Bound期望实际15FAIL：14 CoverageRejected、1原负支持间隙SolverRejected。JSON逐字节等于原500中对应请求；该负对照原文保留。

修复后新空Release及独立checked输出：18个实际GTest中13PASS、5 A-CP FAIL。三个数学测试实际通过：36/37/38与full物理门保持区分；STATIC Full/A-PRED冷启动primal逐值相等；原A-CP/A-PRED/A-ATT真实nominal的effective节点和预留公式。原15首请求有10 Bound（A-PRED/A-ATT各5）；4个A-CP完整coverage path仍负（−.000427、−.000592、−.000742、−.001051），另一个A-CP原支持间隙负，均无可消费witness。独立重放15同字节请求和2,000个连续coverage cells，完整39/42最大差1.3381750568752793e-11；三个变体原公式预留独立通过。

全部原300消融请求随后逐一真实求解，每方法5场景×20个N=20..1端点完整保留。300/300输入记录/卫生GTest通过只证明记录完整；执行资格仍按下表和逐例失败原文判断。

| 原方法 | 请求 | Bound | SolverRejected | CoverageRejected | Bound且完整候选≤50ms | 完整候选>50ms |
|---|---:|---:|---:|---:|---:|---:|
| A-CP | 100 | 44 | 52 | 4 | 34 | 14 |
| A-PRED | 100 | 54 | 46 | 0 | 54 | 0 |
| A-ATT | 100 | 55 | 45 | 0 | 55 | 0 |

此处Bound为原binder **1s离线开发合同**下的完整物理/robust候选资格，含10个A-CP Bound>50ms。既不是完整窗口/控制周期50ms资格，也不是实际执行或触地成功。

独立重放300请求逐字节一致、每组20端点齐全、153个物理Bound、22,730个连续coverage cells；独立RK4、effective generated 39/42、每次reserved final iterate、原完整外39/42、Decimal曲率/区间扣量、源姿态/角速度误差转换及身份/时间逐项复算。最大差3.883543139848733e-11；未调用被测solver/binary、没有直接plant推进。所有失败输入和raw/non-success仍保存，不从raw4推断物理不可行。

剩余147次拒绝分别为：每个方法45次原非成功raw4；A-CP另7次raw0负支持间隙、4次raw0负完整coverage；A-PRED另1次reserved raw0负支持间隙。各原因、N/T、状态、原输入及attempt原文见 `actual_requests.csv`、`actual_facts.json` 和raw/cases。

## 完整耗时与回归

以下是每原请求的完整binder候选评价时间，包含source/资格、实际solver、预留和完整rollout；导出文件时间另在实际命令wall time中记录。它不包含主window选择/owner/命令/执行评价，因此不得代替完整控制周期统计。全部300请求的累积solver API、backend以及各attempt耗时也原样保存。

| 原方法 | mean(ms) | P95(ms) | P99(ms) | max(ms) | >50ms |
|---|---:|---:|---:|---:|---:|
| A-CP | 18.672864 | 65.344201 | 69.775181 | 71.760130 | 14 |
| A-PRED | 10.769184 | 28.069904 | 38.564509 | 41.036591 | 0 |
| A-ATT | 10.607693 | 25.491654 | 29.458439 | 30.538548 | 0 |

A-CP所有5场景N19/N18虽有物理Bound但完整候选仍>50ms；N20有4次负coverage，Combined另有严格负支持间隙。N17等较短原时域存在合法候选，不支持“整个variant物理不可行”的结论。本轮没有删候选、改单候选WAIT、修改原搜索顺序或增加搜索预算；A-CP的合理预算/完整共同任务仍需主任务基于原20输入处理。

相关既有Full回归：9个C++目标共201/201 GTest，以及12/12 CTest（window/task/protocol及独立、owner、guard/coverage/rollout/binder及独立reachability）通过。独立新空Full refinement回归4/4 GTest、2/2 CTest通过，保留原N8 merit raw2拒绝、同输入fixed-step实际PASS和失败/reset不保留primal。没有用这些回归或编译通过替代完整消融执行。

## 保留的测试/封存FAIL与证据

首版新增映射测试因Eigen `auto`懒表达式引用临时矩阵产生错误预期值；改为显式Vector3d后在新checked目录实际PASS，首版6FAIL输出不覆写。独立oracle首轮错误把保存的原forecast当effective ZOH，次轮遗漏NED→deck角速度误差姿态项；两次FAIL保留，按原数学修正oracle后在新输出路径复算通过，未改输入/门/core救援。

`seal_evidence`的HEAD保护校验FAIL也保留：原字段是HEAD文件SHA256，却被错误与commit ID比较。新封存校验按同一文件SHA口径，并另记rev；HEAD文件/index均与原快照逐值相同，reflog没有本轮提交。所有旧3FAIL/2NotRun、native理想double FAIL、原42恢复ΔT和15完整周期超时仍由原封存证据保持，本轮未修改。

命令、环境、退出码和日志SHA在RUN的逐命令 `.result.json`/`.process.json`/`.log`；源码/库依赖快照与SHA、原PLAN/source SHA、原/新actual、拒绝诊断、真实witness、完整coverage行及独立结果均封存。原longest依赖归档SHA256为 `2d6795c4ece269b70badc8eba9995e2e67e73fc072ed72682135dd394594c5c7`。本轮归档位置和SHA见RUN的 `archive_manifest.json` 与 `manifest_verification.json`。

未验收：完整共同三臂执行/窗口与控制周期、A-CP搜索预算及剩余数值拒绝、模拟观测链的校准资格、接触/冲击/反弹/settle。没有SITL/online/hardware、stage/commit/push；GOAL保持ACTIVE。
