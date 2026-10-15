# Center冷启动gap预留模块验收

2026-10-12。编码前理论：`docs/reference/CONTACT_COLD_GAP_RESERVATION.md`。RUN为 `build/contact_cold_gap_reservation_20261012`，全部新build/raw位于 `/var/tmp/contact_cold_gap_reservation_evidence_20261012`。**原15首请求的候选资格/候选50ms改善已实际验证，连续共同执行仍FAIL，离线阶段未ACHIEVED**。real_H=0，joint EMPTY，全部原运行禁令保持。

## 实现与资格边界

只在原reservation/solver .hpp/.cpp和candidate .hpp/.cpp新增显式默认false `use_cold_gap_reservation`。仅offline Center offset0且显式reservation启用时可用。纯seed从原request/forecast位置姿态球、初始UAV球、原motion caps和held-control球构造正gap名义lower，首次真实cold求解直接使用；后续沿原真实validated-primal预留，最多4次不变。保持原Center xyz成本、完整20个T、strict raw gap≥0、全部solver/KKT/dynamics门和完整外39/42。seed不是安全证书，不更改误差球/安全门，失败primal仍清除。

`solve_with_lower_bounds`新增默认false的nominal全步参数，仅将既有 `use_fixed_step_nominal` 明确传入cold lower入口；原3参数调用逐值保持。没有改生成库、baseline、rollout或coverage。原映射模块已另封存（SHA `1f61ed2f1880070ff285469a4d1f49a7d6a8146f7faff7f51c4696bb7e2bc238`），不重分类其5 CP FAIL或14候选超时。

## 实际负对照、原请求和独立重放

新RUN先用原mapped binary实际重现5个CP N20 FAIL：4完整coverage负、1 strict raw gap负，原文保留。新策略development首次5个实际raw0、物理Bound、完整binder28.31–32.45ms，每例2个真实attempt（seeded cold nominal+一次原refine）。首轮GTest5FAIL来自测试错误期望标签RESET_COLD，实际既有固定全步标签为FIXED_STEP_NOMINAL_RESET_COLD；只修测试/oracle标签，保留原FAIL，不改core。

新空Release：原15首请求及2个invalid/history合同共17/17实际PASS，15请求均物理Bound且完整binder≤50ms。独立同字节输入、3,000连续coverage cells、完整39/42、variant effective映射和全部actual lower再验证通过，max差1.3381750568752793e-11；5个seed公式逐值差0。为保护文件另加请求输出存在即拒绝的测试前置，重新构建并在新protected_release目录17/17实际PASS及独立重放PASS，没有覆写旧数据。

全原300请求按原方法/场景/T/序号真实运行（仅CP flag=true，其他方法false），全部原20个端点齐全、JSON逐字节不变：

| 方法 | 请求 | 物理Bound | 实际拒绝 | 候选>50ms | mean/P95/P99/max(ms) |
|---|---:|---:|---:|---:|---|
| A-CP | 100 | 53 | 47 | 0 | 11.826230 / 28.517977 / 29.979442 / 35.417945 |
| A-PRED | 100 | 54 | 46 | 0 | 10.920656 / 28.549794 / 39.425027 / 42.254529 |
| A-ATT | 100 | 55 | 45 | 0 | 10.893946 / 25.831751 / 29.538048 / 32.138374 |

300输入记录/卫生GTest PASS不代表300可执行；162物理Bound和138拒绝都保留。每方法各45原短T nominal raw4拒绝；CP另2 reserved raw4拒绝，A-PRED另1 reserved strict raw gap拒绝。raw4不推断物理不可行；全部original/backend/attempt/诊断以及累计solver/backend和完整候选耗时在raw/cases及 `actual_requests.csv`。候选时间包含完整binder流程，不包含main window/owner/命令/独立实际执行，不得冒充完整周期资格或WCET。

独立全300请求/每组20端点核验通过：162物理Bound、24,390连续coverage cells，max差2.068786808528955e-11；100个非certifying seed公式逐值差0。独立没有调用tested solver/binary或直接推进plant。首轮seed oracle FAIL把实际5ms dense step误当原max refined step；按编码前公式应使用原常量10ms。原FAIL和已经通过的外门重放输出保留，修正oracle后在新输出路径通过，core不变。

原500 request/result SHA与原manifest再次完整核对。相关默认false Full回归9目标201/201 GTest、12/12 CTest通过；新空原Full refinement 4/4 GTest、2/2 CTest通过，保留原N8 merit raw2负对照及同输入fixed-step实际PASS。新增flag invalid/unreserved/其他variant/offset1在backend前拒绝，失败清history后新请求仍明确cold。

## 真实连续执行发现的未完成项

父任务在新空common目录实际接入后，报告原48的CP五scene各采用1个terminal命令后安全恢复；N20/N19/N18候选合法，新反馈/previous下的N17有5个raw4，未到达Tc。路径为 `/var/tmp/contact_cold_common_execution_20261012/cases`，具体原请求/result由父任务封存，完整独立执行正在父任务验收。另1个完整周期timeout保留；不拿本模块300原第一tick请求全0候选超时遮掩新closed-loop失败。

因此当前模块仅证明非certifying求解预留能修复原首入口的候选构造/重复求解成本，**没有完成连续CP时段、全链路50ms或着陆**。下一任务必须同新N17原state/actual previous/序号及前3真实history实际复现；核对seed上下gap关系和显式resetcold是否丢失合法相邻history，再先理论后新构造并独立完整执行。不能换输入、提升失败primal、缩球/放门或重分类本轮FAIL。

命令/配置/环境/退出码/日志SHA、原/新源与依赖快照、原15/300 actual、完整覆盖和独立数据、全部旧/新FAIL都保存。归档位置/SHA及逐member验证见RUN的 `archive_manifest.json`、`manifest_verification.json`。不stage/commit/push，不修改shared总览计划；GOAL保持ACTIVE。
