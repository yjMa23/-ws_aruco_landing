# 同请求终端候选、来源绑定与必要可达性：验证报告

日期2026-10-11，状态 **CONTACT_TERMINAL_REQUEST_BOUND_WITNESSES_VERIFIED**。范围仅 `OFFLINE_KNOWN_SYNTHETIC_REAL_SOLVE_BOUND_WITNESS`；最终GOAL未完成，runtime/formal=false、真实H=0、联合预测/执行资格EMPTY。

## 实现与数据边界

先冻结[理论](../reference/CONTACT_TERMINAL_CANDIDATE.md)和[构建§17](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，qualification_contract记录源码不存在及原门；随后新增ROS-free ContactTerminalCandidate，只登记到新的standalone。旧point/guard/coverage/rollout/nominal/solver、package CMake、默认配置与qualified库不改。无新依赖，不订阅/发布ROS/PX4，不读取未来actual state。

实例独占guard和原solver，输入深复制后只对自己的request实际solve；没有外部result/candidate晋升接口。原semantic VALIDATED_CANDIDATE/raw0、同N/fixedT和同request独立validator全部通过后，controls及hold endpoints从原实际candidate/trajectory构造，完整refined rollout/path39/terminal42正余量才保存私有witness。失败清witness/history，公开raw/attempt diagnostics始终无candidate。

packet/solve的epoch、时间基准、canonical local_ned coarse p/v/q（精确±）/NED angular mean逐值匹配，无正tolerance；zero desired p/v以外reference明确拒绝。packet来源序号和请求序号分开：同一完整不可变packet可支持多个递增请求；所有metadata/points/channel/误差/whole界逐值比较，artifact SHA一个标签不能冒充来源。内容变化必须经原严格ingest，同seq变更/回退拒绝，不能改source sequence伪造新预测。全部使用仍经原prepare的age/H/clock/generation门。

view以当前完整ContactPredictionUse、request_sequence、fixedT及held控制误差策略匹配私有snapshot；state、previous控制/球、初始p/v/SO3/rate球、physics、whole运动界及clock/contact时间球任一变化，或物理now推进任意量，都撤销witness/history。相同epoch reset也增generation并清request/source cache。这里只支持数值求解冻结物理时钟，尚无实际延迟采用/在线执行资格，任何真正物理推进必须重新请求。

必要可达性使用冻结30N推力box推导 A=g+30/m，以原足端非穿透/横向deck几何及0.01m gap upper推导COM capture sphere；初始p/v球、时间支持和deck位置球/速度扩大可达半径。只有严格正分离下界才提前排除；通过该筛选不代表可行，更不允许COMMIT。binary64/FE_TONEAREST、outward正项与固定1e-9+2e-12预算保持，overflow/rounding异常无可消费payload；旧point/libm/ODE全域formal资格仍false。

## 实际测试与独立验收

| 当前入口 | 实际结果 | 新RUN内证据 |
|---|---:|---|
| 新绑定/可达性GTest | 23/23（22主入口+1相邻history补充） | standalone_bound_final/contact_terminal_candidate_test.gtest.xml；admissible_history.gtest.xml |
| 原point/guard/coverage/rollout GTest | 12/25/23/18全部通过 | 同目录四XML |
| standalone完整门 | 6/6主入口；最终独立参考单独exit0 | 同目录ctest.xml；bound_final_suite.result.json |
| 独立Decimal严格可达球 | 400/400，204排除/196不排除 | independent_reference_physics_final.json |
| 解析admissible单足capture draw | 8,000/8,000不被必要球错排 | 同上 |
| 球/时间单调 | 1,600/1,600 | 新GTest；各400×4 |
| 原NMPC完整相关入口 | 22/22 | regression_ctest.xml |
| 原预检、固定ROLL、冻结HEAVE | 6/6预检；两原replay exit0 | regression_preflight.xml及两个result/log |
| NMPC GTest XML（含legacy重现） | 65/65 | regression/standalone/*.gtest.xml |
| 安全包级GTest / CTest | 565/565、33/33 | colcon_build/test_results及package_results.log |

raw colcon598=565例+33包装；新22只在offline standalone，不将package旧模块、重复phase、preflight包装和legacy断言重复算成独立实验。真实solver/生命周期、固定ROLL/HEAVE、六场景、四消融、warm/cold/reset/失败清history及完整原名义precontact runner本轮重新运行；A-CP raw2/.25s原失败依原期待保留。22包装还包含allN数学、独立曲率、continuous plant；这是旧名义协议回归，不能称新window四态任务闭环或触地成功。

新23例覆盖五场景/原infeasible、request/source/epoch/generation/state/previous/physics/reference/frame/T不匹配、精确mean及时间一ULP拒绝、q精确反号、当前反馈完整身份失效、初始/控制球变化撤销、same-epoch reset、失败清history、source回退、同source不同request/T、同seq payload/channel/whole界/hash变化、H0/clock/stale/OOD、缺终点/细网格、实际短时solver失败、大小球及首命令slew、冻结30N/0.01m边界、非法rounding/overflow。相邻history补充在实际有效N20→19、同source/fixedT反馈上设置warm control臂（必须接受warm），另一个实例先触发view当前球变化拒绝，再给同一相邻请求（必须cold），直接避免因非相邻时间自然拒绝warm而制造清history假证据。仅初次validated控制用于显式合成下一反馈，失败之后不推进plant。没有将任何失败candidate作为假命令，binder command/plant advance=0。

独立Decimal90位由精确binary64参数/输入重建可达半径和距离，严格要求C++球≥参考、距离/分离下界≤参考，无正比较容差。另以独立解析常姿态thrust轨迹和单足capture几何作8,000个draw；这是确定实现测试，不是可达性充分证明、安全概率或多足稳定性。

新实际13条保存记录含12次backend调用：五原可行场景small球各有完整1s/200cell同请求witness；small_ball重复combined对照；same-source request101/T1s、request102/T0.95s各独立实际solve（N20/19，200/190cells），source packet保持相同201点。共8正witness是条件记录，不当8次实际着陆或独立随机样本。infeasible提前必要条件排除，无backend；短T=.05s实际solver失败；large球即使必要筛选不排除也被完整coverage拒绝。原保守ROLL和q反号仍两次coverage拒绝。独立JSON核对request/result/source/coarse时刻/initial/previous/controls/正margin及全时段deck解析V/A/W/B与实际held UAV V/A/W充分上界，未用actual未来state校正预测。

13个完整evaluate记录（含前端拒绝）mean/P95/max=17.140/25.518/26.807ms；12个保存实际solver请求mean/P95/max=16.355/22.866/24.497ms。完整evaluate包含输入复制/检查、solver、rollout、绑定保存；constructor及view单独API不在request计时。这些小样本只满足原1s离线开发门，不证明50ms实时/WCET；其余unit calls没有逐条导出，不能把本表称全部test调用的全时统计。完整旧任务统计另属名义回归，不能与新candidate记录混合。terminal是precontact/capture代理，未发生碰撞/触地/反弹/settle测量。

## 首次失败、协议区分与修复证据

first_suite实际exit8，新18例15通过/3失败，独立门因前置失败NOT_RUN，standalone/cases、日志、first_failure_sources保留。首fixture额外使用过宽deck[40,20,3,4]、UAV[40,35,3,4]，ROLL和q反号的原nominal raw0仍被robust coverage拒绝；没有把该输入变成PASS。verification_supplement先登记另一协议：沿已验known-synthetic界deck[5,2,3,1]、UAV[5,20,3,4]，原request/mean/control不改，独立全区间解析界须通过；新增负回归重新运行原保守输入，保持拒绝。五场景正记录只属于这个不同已验证协议。足端边界fixture原把foot_z-rBG_z=.197写成.20，造成位置错3mm；更正为实际geometry公式，原0.01门未改。

原只比均值的view缺口先写CurrentBallOrAuthorityChange测试，repro_view实际exit1/五变更均复现旧witness仍可读；pre-fix XML及源码保留。修复统一view入口为完整当前执行集合/物理界匹配，最终同用例通过，不重写旧模块。首次19例/六门、view修复20例/六门、source复用22例/六门与最终不同T22例/六门分别保留，不能覆盖或累计成更多独立单测。

独立capture physics收口审计发现早期draw取任意推力方向但未同步转动杆臂，它只检验外包球而非一致的固定初始姿态plant draw；原Python/结果保留。先登记capture_draw_physics_audit_contract，再改为初始I姿态、held [T,0,0,0]、贯穿完整时段的初始p/v draw和level deck单足捕获，8,000 draw及其余400 Decimal/13记录独立门重跑exit0。最终权威为independent_reference_physics_final.json；旧6门中的早期draw结果不作物理一致性证据。C++与原请求/候选输入不变，不重复solver/plant回归。

## 复现、工具链与保护

新RUN=`build/contact_terminal_binding_20261011`。按[指南§17](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)使用新的RUN/build/cases；所有证据独占拒绝覆盖。实际GCC11.4、Eigen3.4、GTest1.11、CMake3.22.1、Python3.10.12/NumPy1.26.4、原pinned acados库。理论/source_reuse/distinct_T/verification补充均在相应实现前冻结；各process/result记录argv/env/PID/exit/log SHA，current CMake source不使用用户绝对路径。

原22门configure/replay/preflight命令在regression.py及各result，所有原可写路径映射本RUN/regression；qualified/default/冻结失败输入只读。package只审计33个纯C++ targets，不launch/node/SITL，最终header安装SHA与source一致；已有unused parameter warning保持。本轮12文件白名单；十个历史RUN、范围外dirty/untracked、HEAD/branch、完整index、冻结baseline与qualified库在最终protection比较中必须不变。最终source_manifest/artifact_manifest/actual_facts_final/qualification_decision另存，本报告不将初次源码SHA当最终源码。

## 剩余阻塞与下一动作

现在有同request/result/T/source/完整当前执行集合的离线数值witness，以及必要reachability；下一步实现有限candidate opportunity选择、硬门前提下迟滞与固定T锁定，WAIT/COMMIT/RECOVER/ABORT及独立恢复、人工中止、ownership请求/反馈分离，再运行完整新离线任务、公平冻结baseline及必要消融。不能用不同T双请求模块测试替代完整四态任务。

真实joint prediction/execution/可信时域仍EMPTY/H0、formal point/libm/ODE未资格化；真实PX4控制采用/唯一权、接触反弹/稳定性需授权与独立证据。所有SITL/online takeover/dynamic descent/contact/formal capture/hardware禁令保持，本轮未stage/commit/push/reset/clean。当前 [[GOAL:CONTINUE]]。
