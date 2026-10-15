# Terminal NMPC Synthetic Closed-Loop Validation

## 当前结论G：2026-10-11 固定终端时刻完整名义precontact闭环

当前离线状态为 **`TERMINAL_NMPC_FIXED_T_PRECONTACT_CLOSED_LOOP_QUALIFIED`**：固定绝对终端时刻、N20→1的五个原可行场景均完成20次控制和完整1秒，独立连续plant的实际path39、terminal42、raw gap与数值区间包络通过。沿用EXACT/cond_ric0/PROJECT backing/tol1e-8及统一曲率guard；默认GN、guard默认OFF和BL0/BL1/BL2冻结基线保持。

本轮原42/42与新增22/22 GTest、48/48原Python门通过；22个不同CTest包装在原回归/plant/完整场景三个阶段全部通过，其中新增22包含21例主阶段与3call模式/T失效补充门1例。安全包级487/487 GTest、29/29 CTest，独立ownership70/70、1/1通过。allN零solve数学162/162、故障1029/1029；177条实际backend记录的2100有效曲率事件通过独立NumPy复核，7个注入失败事件单列。

完整四消融实际3/4到达precontact包络；A-CP在0.25秒raw2/NOT_CONVERGED，无失败命令或plant推进。所有完整场景请求含失败的max=270.373ms，只满足1秒离线开发门。当前证据根为`build/terminal_nmpc_full_duration_20261011/`；真实触地/碰撞/反弹、预测校准与窗口任务链、真实PX4和完整冻结baseline对照仍未完成，下一任务为独立接触可行窗口与四态离线模块。`U_terminal^qual=EMPTY`及既有运行禁令保持，未stage/commit/push。

### G1. 实现、准入与真实身份

编码/求解前的I/O、理论与验收登记于计划§22及指南§12；补充自动模式/T门在§22.7先登记。RUN=`build/terminal_nmpc_full_duration_20261011/`，HEAD/branch仍`938943a70b11ba569341f5809e6c9a7b82c88e7e`/`feature/predictive-landing-window`。源模型、生成数学、原trajectory及short runner不改，只泛化solver有效N和新增offline plant/runner/test。每次capsule变化先创建新实例成功，再恢复/释放旧guard；新capsule不搬dual，fixed warm精确尾段reroll。

N20原request/initial/candidate JSON整对象和binary身份继续通过；fixed JSON保留有效前缀及完整21输入nodes/time，无backend的initial=null。fixed/non20旧binary写入明确拒绝。全部N1..20真实capsule/layout/condensing/guard零NLP/QPsolve先通过，随后原全部16门通过，才执行新的缩短求解。

运行库为旧qualified只读EXACT/cond_ric0/PROJECT/tol1e-8，SHA=`b73525a8abdba0d863a5c78e00ab57a616afc419e1d4cf2b4d3e0913552224e7`。`actual_facts.json`记录ldd/二进制/源码SHA及编译flags。原ROLL/HEAVE/default JSON SHA不变；新allowlist32项，旧24项allowlist和Git index保持。

### G2. 数学、故障与生命周期

allN模块3/3 GTest、独立NumPy162/162样本通过：TᵀHT/谱/rho/PROJECT/实际ric0凝聚/固定初态等式降维，N1解析与A0/S0不贡献，threshold nextafter全部覆盖。1029故障例覆盖每个后续stage等式类别、非有限/overflow/索引/PROJECT backing/注入等；非法先拒绝且原QP字节不改。独立故障审计只复核覆盖/schema/记录；实际byte-equality来源为C++，不能称Python重新计算了原内存。N1 finite-A tangent overflow按数学记NOT_APPLICABLE，原13故障fixture未删。首次与最终fixture重复不算不同实验。

plant12/12：hover/freefall/三轴指数/q±/收敛/非零杆臂/gap导数/全部39与42/冲击平滑和raw/间隔内隐藏违反/非法参数事务失败。独立Python重构实际deck/contact/constraints/interval与.0025和解析ZOH，在1825 samples/1650interval上无差异门失败；geometry最大3.5527e-15、interval最大2.2204e-16。区间名NUMERICAL_INTERVAL_ENVELOPE_NO_FORMAL_ROUNDOFF_PROOF，负下界拒绝为UNRESOLVED，无概率解释。

新完整测试6/6原GTest+1/1补充：grid拒绝、全21节点校验、warm精确tail/新capsule、fresh/reset、失败空candidate与清history、N1terminal/unused-tail、五场景实际1s、证书零执行、四消融结果。补充三次同N20/无reset请求证明固定T改变及切rolling自动cold，初值u=实际previous、pi/lam=0。177条实际backend记录共2100有效curvature events独立通过；7个注入失败事件不获数学PASS信用、raw保留且无candidate。callback数不等于QP次数。

### G3. 完整实际轨迹与消融

原五可行成功5/5（每个20commands/1s/221samples/200interval），INFEASIBLE正确证书1/1（0backend/0command/0time）。四消融实际precontact成功3/4；A-CP request5 raw2/NOT_CONVERGED，保留5commands/.25s/56samples/50interval和失败输入，未执行失败candidate或advance。以下值为实际末态，只有完整者在固定T评价；A-CP为.25秒prefix，INFEASIBLE为t0，不是终端/触地。

| 场景 | 实际状态/时长s | 水平误差m | 最大支持点法向绝对速度m/s | 最大切向速度m/s | 姿态误差rad | 角速度误差rad/s | 平滑J N·s | 平滑E J | actual max违规 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| A-ATT | PASS/1 | 0.0011014823 | 0.0036573969 | 0.00085531992 | 0.014208076 | 0.019905702 | 0.0001892598 | 9.2870052e-09 | 0 |
| A-CP | PREFIX/.25 | 0.00012757349 | 0.068341598 | 0.020782701 | 0.0074304549 | 0.024842797 | 0.10783492 | 0.0029975883 | 0 |
| A-FULL | PASS/1 | 9.7000838e-06 | 9.5450685e-05 | 4.8520741e-06 | 5.1196269e-07 | 2.2119577e-05 | 0.00019110533 | 9.4444334e-09 | 0 |
| A-PRED | PASS/1 | 0.061373918 | 0.0021864512 | 0.0066191369 | 0.0075376229 | 0.013251839 | 0.00018456302 | 8.8380574e-09 | 0 |
| SYN_COMBINED | PASS/1 | 0.0010226814 | 0.00070219649 | 0.0027818006 | 0.0062263715 | 0.0038109751 | 0.00018974609 | 9.3187501e-09 | 0 |
| SYN_HEAVE | PASS/1 | 9.6965677e-06 | 9.5456808e-05 | 4.8503052e-06 | 5.1193517e-07 | 2.2120666e-05 | 0.00019111369 | 9.4452601e-09 | 0 |
| SYN_INFEASIBLE | CERTIFICATE/0 | 0 | 0 | 25 | 0 | 0 | 8.4064327e-05 | 1.8274854e-09 | 0 |
| SYN_ROLLPITCH | PASS/1 | 0.0016926309 | 0.00098529965 | 0.0040766119 | 0.0090233097 | 0.005540216 | 0.000189102 | 9.2593722e-09 | 0 |
| SYN_STATIC | PASS/1 | 9.7000838e-06 | 9.5450685e-05 | 4.8520741e-06 | 5.1196269e-07 | 2.2119577e-05 | 0.00019110533 | 9.4444334e-09 | 0 |
| SYN_TRANSLATION | PASS/1 | 9.7000838e-06 | 9.5450685e-05 | 4.8520741e-06 | 5.1196269e-07 | 2.2119577e-05 | 0.00019110533 | 9.4444334e-09 | 0 |

支持点最小gap和间隔下界逐场报告如下；actual terminal=null表示未到固定T，不填0。raw冲击代理J/E/separation与全部sample的平滑值在episode和独立summary保存，平滑epsilon导致静止时代理也可非零；代理不是实测碰撞/反弹。

| 场景 | min raw gap m | min interval bound m | actual terminal min margin | request mean/P95/P99/max ms |
|---|---:|---:|---:|---|
| A-ATT | 0.00197453197 | 0.001912324 | 0.00997607817 | 6.28097/19.0574/20.4622/20.8135 |
| A-CP | 0.00412918577 | 0.00406652557 | null | 151.56/262.982/268.895/270.373 |
| A-FULL | 0.00416260149 | 0.00410041239 | 0.0208130074 | 9.56331/28.4894/64.3918/73.3674 |
| A-PRED | 0.00262484912 | 0.00256332177 | 0.0186432464 | 5.80281/11.8763/21.6453/24.0876 |
| SYN_COMBINED | 0.00317468945 | 0.00311246963 | 0.0158734472 | 8.4383/30.8714/60.4645/67.8627 |
| SYN_HEAVE | 0.00416268191 | 0.00410046404 | 0.0208134096 | 8.93674/17.7142/57.4313/67.3606 |
| SYN_INFEASIBLE | 0.03 | 1 | null | 0/0/0/0 |
| SYN_ROLLPITCH | 0.00271797298 | 0.00265578679 | 0.013592756 | 17.2737/72.0665/79.6477/81.543 |
| SYN_STATIC | 0.00416260149 | 0.00410041239 | 0.0208130074 | 9.56262/23.986/67.3265/78.1616 |
| SYN_TRANSLATION | 0.00416260149 | 0.00410041239 | 0.0208130074 | 8.96247/22.2493/60.6539/70.2551 |

完整场景合计167requests（含证书/失败）、166backend、165commands；whole-request mean/P95/P99/max=14.4058707/69.537387/227.755759/270.373012ms，后两项受到A-CP失败请求影响；不能排除失败再报速度。候选/initialization/guard trace复制/validation计入complete request，backend timing单列。certificate elapsed=0为原实际记录值，非未来零开销保证。原1s开发门通过，不称50ms实时或WCET；实际gap仍2–4mm，无碰撞。

### G4. 回归计数、失败留存与复现

| 范围 | 真实通过计数 |
|---|---:|
| 原GTest（generated7/solver21/fixed1/short4/guard9） | 42/42 |
| 新plant12/allN3/完整6/模式补充1 | 22/22 |
| 原Python | 48/48 |
| 原16 + plant1 + 新fixture/完整5的不同CTest包装 | 22/22 |
| legacy GTest（单列） | 1/1 |
| 安全隔离包GTest / CTest | 487/487 / 29/29 |
| 独立ownership GTest / CTest | 70/70 / 1/1 |

不同阶段的重复fixture/Python和ownership与package重复不叠加。新mode补充为直接GTest单例，不另虚构CTest包装。colcon原516 tests是487例+29包装。original_python_complete_ctest.xml保存48例完整输出；最初CTest默认1024-byte JUnit截断保留，由无solve只读Python复核补齐输出，不因缺日志假推计数。

基础设施/证据修正全部留存：initial/candidate新元数据使原zero sample整对象身份失败（preflight5/6）；whole request metadata导致原14/16；中间LD_LIBRARY_PATH漏传exit8；最终旧N20 JSON schema逐字段恢复、原测试/阈值/输入不改，6/6与16/16重验通过。独立event CLI整数列表首次exit2只修命令，未追加solve。预登记import新建一个旧RUN缓存的副作用已将精确bytes归档并仅移除本轮新文件，旧existing缓存/目录保留，最终保护全量核验。collector手写selftest COM高度错误已记录，只修测试fixture、不改公式；正式独立评价使用已冻结script。

权威产物：`actual_facts.json`（真实XML/指标/ldd/SHA）、`independent_actual_review/summary.json`/`sample_audit.json`/`episodes.csv`、`final_actual_event_reference.json`、`math_preflight/independent_reference.json`/`independent_fault_reference.json`、`full_duration/*/episode.json`及每request JSON、`lifecycle_supplement/`、`original_final/`、`completed_test_artifacts_before_supplement/`、`fixed_ablation_failure_manifest.json`、每操作process/result/log、最终`qualification_decision.json`/`evidence_summary.json`/`protection_comparison_documents_verified.json`。全部命令和环境可重放，新运行必须用新RUN/独立cwd，不覆盖已有证据；完整构建与顺序见指南§12。

科研图另存`figures_supplement/actual_traces_focus.png/.pdf`，保留初始完整图；无执行的INFEASIBLE以t0证书单独注明，九条已执行轨迹和A-CP失败点全部保留。root视觉检查无截字。

### G5. 剩余工作

下一最小模块为有类型uncertainty与可信时域驱动的contact-feasible window及WAIT/COMMIT/RECOVER/ABORT离线链，先用KNOWN_SYNTHETIC确定性集合独立验证单调收紧/可达性/witness/异常/任务退出，再完成预测校准和冻结baseline完整比较。现有正式held-out10/10 NOT_CALIBRATED、trusted horizon=0的结果不能通过调参/混用held-out救援。真实PX4执行模型/接口、接触/反弹/settle和正式统计仍未通过；所有既有禁令保持，GOAL继续。

---
## 历史结论F：2026-10-11 统一可行方向曲率guard实现与单一配置资格化

**`TERMINAL_NMPC_CURVATURE_GUARD_NUMERIC_QUALIFIED`**，**`TERMINAL_NMPC_FULL_DURATION_CLOSED_LOOP_NOT_VERIFIED`**。本轮将统一guard实际接入SQP与零solve evaluator，单一配置同时通过全部原必要门。默认GN/JSON、guard默认OFF、BL0/BL1/BL2冻结基线、物理/history阈值、原fixed输入与旧证据保持。仅授权离线开发；不stage/commit/push、不启动SITL/PX4/Gazebo或真实接触。E/D/C/B为历史结果。

### F1. 契约、实现与可复现身份

编码前在[plan §21](../plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md)和[构建指南§11](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)冻结I/O、假设和验收。新RUN=`build/terminal_nmpc_curvature_guard_qualification_20261011/`；checkout/branch/HEAD仍`/home/j/ws_aruco_landing`、`feature/predictive-landing-window`、`938943a70b11ba569341f5809e6c9a7b82c88e7e`。日志由evidence.py独占创建，记录command/PID/exit/elapsed/log SHA；qualifier无新依赖、无第三方或generated C手改。

control OFF与guarded ON三个执行目标均链接同一标准EXACT/cond0/PROJECT/tol1e-8库，SHA=`b73525a8abdba0d863a5c78e00ab57a616afc419e1d4cf2b4d3e0913552224e7`。全有效JSON和18项以上公共数学C身份门通过，实际runtime路径、epsilon=1e-4、NLP/QP容差、QP classical、凝聚block属性均核验。ROLLPITCH SHA=`25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250`；HEAVE=`5964302df152a83d0550f0533aa755933bf7120468e91b81387ba6e3849e08a4`；zero sample=`5ade61c544cda7cb9e300ed9f08ea69276c29b9d991d4289fe8dce4b2bc6f283`。旧snapshot previous_control与binary字节未改。

每capsule保留native PROJECT config/opts/memory，安装前验证callback backing，销毁/重建前恢复原config。无全局map/TLS。每callback读取实际H+LM/A/B，检查14个初始状态被合法且唯一固定（含控制memory），递推delta-z0=0的T，构造80维Hred。lambda_min>rho时QP零写；lambda_min<=rho调用native PROJECT，再核验有限且正曲率。rho=64*eps*80*max(1,||Hred||inf)为预注册数值预算，不是严格总前向误差界。非有限/overflow/索引错误先拒绝；异常不穿C栈，backend真实raw保留但无candidate、清history且不cold retry掩盖故障。backend后诊断异常同样清history；错误文本分配失败也返回语义失败。

### F2. 模块与独立数学门

真实PROJECT capsule零NLP/QP solve模块9/9 GTest通过，24病例含正分支全原始RSQrq内存逐位保持、非凸stage但正Hred、负/零PROJECT、nextafter阈值below/equal/above、NaN/Inf、有限递推/THT/绝对行和溢出、合法范围重复idxe/idxb、错误等式类别、fault reset和双capsule隔离/析构恢复。13故障名字在运行前qualification_contract.json冻结，不按失败结果自动接受。两个callback入口以及native rhs/dual no-op均覆盖。

独立NumPy不用CasADi/acados/solve，沿用严格逐元素门`1e-9+2e-12*max(1,abs(reference_element))`，核对原H/A/B、独立THT、Eigen谱/rho/触发、native eigenclip PROJECT和修改后谱。最终源码review_final阶段由单一独立suite核验62项、331事件记录PASS（两次24病例+zero1+实际35个记录solve的282callback），其中own HEAVE prefix/warm/fresh-cold的25事件按当前完整LastTest.log唯一marker选择。初版306+25检查原样保留，不叠加为独立实验。原零solve样本lambda_min=.005590842088234482、rho约9.86e-10，不投影且H前后相同；调用前后primal/dual逐位不变、非H数据保持。实际A-ATT首事件原min=-1.095192074445505，rho=9.713335245831763e-10，PROJECT后min=.005654638972413124；同一规则处理所有场景，不按variant择优。

缓存Hessian字段明确为POST_REGULARIZATION_CACHE_WITH_LM，不与原Hessian混称。callback次数含成功终止的正则化调用，不等同QP次数。matrix trace拷贝计入完整request，backend计时含guard计算但不含返回后的trace拷贝/candidate validation。

### F3. 全部原数值门与失败合同

| 本轮单因素臂 | GTest（当前suite） | Python | landing CTest | 含legacy/scalar包装 | 退出码 |
|---|---:|---:|---:|---:|---:|
| control OFF | 30/32 | 48/48 | 11/13 | 13/15 | 8 |
| guarded ON | **42/42** | **48/48** | **14/14** | **16/16** | **0** |

ON 42例=原generated7+solver21+fixed1+closed-loop4+guard-math9；legacy1与scalar单列。预检两臂6/6通过，ON新增模块9例与2个真实故障history测试亦先单列执行，不能加作当前suite独立总数。OFF独立cold/reset ROLL raw0，但原prefix1 cold raw4/target NOT_REACHED（replay exit1），完整2个必要门失败原样保留。

ON ROLL fresh/reset raw0 SQP6，normal prefix0/1均raw0，normal fixed warm raw0 SQP11；完整请求分别18.131/17.625/16.493/16.804/30.356ms。冻结HEAVE fresh/reset raw0 SQP9、normal prefix0 raw0 SQP6、normal fixed warm raw0 SQP7，分别26.992/26.925/16.498/18.785ms；自身HEAVE相邻warm/fresh-cold同语义且raw0。cold/reset初值与最终z/u/pi/lam逐位一致门通过，原previous_control匹配门不改。

实际故障链：静态validated→只执行该合法命令的plant step→合法相邻请求注入callback故障→backend实际raw0仍返回SOLVER_FAILURE/空candidate/单attempt→同一未执行请求正常RESET_COLD并validated。外部before_backend异常也不伪造backend调用，清history后同请求恢复。原六场景各3周期与FULL/A-CP/A-PRED/A-ATT各2周期全部通过；不可行certificate为零backend、零plant推进；所有失败仍不能产生命令或推进plant。

### F4. 短周期执行与耗时的实际范围

五个可行reference fixture通过5/5，每个只执行.15s；不可行正确拒绝1/1；消融各.10s。除候选约束违反列外，以下指标从实际推进的plant状态计算；约束违反由候选路径/终端最小margin计算。终端预测另有predicted_terminal字段，均不是触地成功率或触地误差：

| reference | 实际末态水平误差m | 实际gap m | 法向速度绝对值m/s | vt m/s | 姿态失配rad | 角速度失配rad/s | 最大冲击代理J N·s | 候选max约束违反 | 完整request max ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| SYN_STATIC | 8.72261359e-07 | 0.024332131 | 0.0374889222 | 0.000124194017 | 1.9736348e-05 | 0.000406559159 | 0.0675547929 | 0 | 21.046 |
| SYN_TRANSLATION | 8.72261359e-07 | 0.024332131 | 0.0374889222 | 0.000124194017 | 1.9736348e-05 | 0.000406559159 | 0.0675547929 | 0 | 20.318 |
| SYN_HEAVE | 8.69486733e-07 | 0.0243319085 | 0.0374892139 | 0.000124208806 | 1.97238242e-05 | 0.000406632009 | 0.0675576165 | 0 | 15.303 |
| SYN_ROLLPITCH | 0.00177222822 | 0.023119141 | 0.0441732179 | 0.0121324911 | 0.00707811558 | 0.0405556668 | 0.0678118683 | 0 | 19.045 |
| SYN_COMBINED | 0.00113986007 | 0.0235745811 | 0.0417316864 | 0.00797278106 | 0.0047059765 | 0.0276078373 | 0.0676554492 | 0 | 24.588 |

实际gap约.023–.024m，未触地；actual状态/控制、impact energy、separation proxy和min_gap，以及候选路径/终端最小margin在完整日志和actual_results_guard_final.json分别保存；尚未独立计算实际plant的全部39/42约束margin。35个记录solve的完整时间mean/P95/P99/max=19.406/27.193/29.440/30.356ms，17 cold+18 warm均raw0。282实际callback中4次PROJECT、278次不写回、0无效；这仅是已记录序列的观察，非所有程序路径最坏时间或未来安全概率。

1s离线开发deadline门通过；仍不能宣称50ms实时资格。无独立连续ODE实际plant、完整着陆时段、碰撞/反弹/settle动力学和基线完整周期对照，因此未完成总GOAL。

### F5. 相关回归、证据与下一工作
最终审查补充：callback失败先清history/candidate，再以try/catch保护错误文本赋值；两臂最终源码重新构建并重跑上述全部门，未模拟全局分配器耗尽。旧两臂完整LastTest.log及11个GTest XML共13文件归档在pre_review_suite_archive/manifest.json并逐个核对SHA，初版collector/独立summary保持。重复模块使用TERMINAL_GUARD_MATH_WORKDIR新cwd，原O_EXCL保护与全部测试门未改。最终collector同时索引review_final/preflight_final的实际runtime/primal-dual证据，计数只取当前完整suite。


新隔离colcon安全回归487/487 GTest、29/29 CTest；原始colcon516 tests,0 errors/failures/skipped是包装汇总。独立ownership70/70 GTest、1/1 CTest通过，其与package重叠不累加独立实验。原unused-parameter warning保留，无相邻代码修改。一次嵌套configure尝试因exclusive日志旧名被拒绝，exit1保留；使用新名直接cmake完成，未覆盖旧日志。OFF数值失败不改判。

权威文件：qualification_contract.json、actual_results_guard_final.json、runtime_linkage_guard_final.json、independent_review_final_reference/summary.json（初版两份独立summary保留）、control/review_final/preflight与guarded/review_final/preflight_final、两臂review_final下replay/heave_replay、ctest_final.xml与完整LastTest.log、每个operation的process/result/log，以及最终qualification_decision.json、protection_comparison_documents_verified.json与evidence_summary.json。保护检查须覆盖dirty/index、原allowlist外文件、四个protected、四个历史RUN、默认config/math generator/trajectory/runner；不得stage/commit/push。

下一未完成实现为固定绝对终端时刻的完整离线演练：原DISCRETE F硬编码.05，不能改Ts伪造缩步。另行冻结N20→1 capsule/layout/guard泛化合同并独立验证，使用收敛的连续ODE plant和区间内support-gap边界评价，再接确定性window/state-machine/full-baseline离线链。现模型最多PRECONTACT_ENVELOPE_REACHED，不能声称真实接触/反弹。正式uncertainty held-out/真实PX4接口/执行模型/接触禁令不因数值资格解除；详见[NEXT §10](../plans/NEXT_DEVELOPMENT_PLAN.md#10-当前授权下一任务)。

---

## 历史结论E：2026-10-11 部分凝聚修复与正则化资格化

**`TERMINAL_NMPC_NUMERIC_CONFIGS_NOT_QUALIFIED`；默认仍`TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED`。** 本轮实现并验证了独立condensing/PROJECT/stationarity选项及实际运行时证据，原固定ROLLPITCH和冻结HEAVE已在EXACT0通过，但还没有同一配置通过全部必要门。不能将EXACT0的固定请求成功与PROJECT的消融成功拼成整体PASS。用户GOAL授权继续离线工作；默认GN、冻结BL0/BL1/BL2、原物理/history门、SITL及真实控制禁令保持，未stage/commit/push。下方D/C/B为只读历史结果。

### E1. 预注册、输入与真实运行身份

协议先于对应编码/求解登记在[implementation plan §18–20](../plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md)。新证据根目录`build/terminal_nmpc_condensing_qualification_20261011/`，真实checkout/branch/HEAD仍`/home/j/ws_aruco_landing`、`feature/predictive-landing-window`、`938943a70b11ba569341f5809e6c9a7b82c88e7e`。每个操作独立进程/输出目录，所有命令、PID、配置、退出码、完整日志和hash在`*.process.json/*.result.json`。三臂公共generated数学C字节相同，NH0=39/nbx0=14/lam0=106，原模型、场景、周期、初始化和candidate门不变。

| 身份 | SHA256 |
| --- | --- |
| 原ROLLPITCH binary | `25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250` |
| 冻结HEAVE binary | `5964302df152a83d0550f0533aa755933bf7120468e91b81387ba6e3849e08a4` |
| 原已验证prefix数学样本 | `5ade61c544cda7cb9e300ed9f08ea69276c29b9d991d4289fe8dce4b2bc6f283` |
| 默认GN config（未修改） | `13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466` |
| EXACT0/NO_REGULARIZE库 | `9a4d075749a0509f74645f62800b96ab3ce17e89095744e66af2ed5c57b55b65` |
| EXACT0/PROJECT库 | `b73525a8abdba0d863a5c78e00ab57a616afc419e1d4cf2b4d3e0913552224e7` |
| PROJECT精度臂库 | `fc1421a62b17b824ac9fab2a667a2185739b2014a2425750641360fe54873004` |

CasADi3.6.7、acados commit43354449192aa51557abda37d1bc17d907077354及依赖未修改。各次JSON全有效options差异分别仅cond_ric1→0、NO_REGULARIZE→PROJECT、nlp_solver_tol_stat1e-8→1e-11；输出路径单列。SQP setter会将stationarity值同时传给HPIPM，因此精度臂真实NLP tol_stat和QP res_g_max均1e-11，其他三容差仍1e-8，qp_solver_tol_stat保持null，没有偷偷额外override。default generator省略选项仍GN/cond1/NO_REGULARIZE/1e-8。dladdr/ldd/readelf指向各自库，最终索引`runtime_linkage_final.json`。

### E2. 部分凝聚前提与独立数学证据

先于新求解，直接读取旧RUN原actual cache99的H/A/B，独立运行pinned HPIPM equality reduction和partial-condensing API，**NLP/QP solve均0**。按真实nx0=0、blocks=[4,4,4,4,4,0]、块内逆序controls和cond_last_stage构造NumPy `S^T H S`，另验证可行投影`T^T H T`。旧archive缺失的affine q/r/b/inequality Jacobian明确补0，仅核验二次矩阵/动力学，不能称完整affine QP replay。

| 原EXACT缓存样本 | cond_ric1 H最大误差 | cond_ric0 H最大误差 |
| --- | ---: | ---: |
| ROLLPITCH prefix | 3122.999274 | ≤5.6844e-14 |
| ROLLPITCH fixed cold | 4758.082158 | ≤5.6844e-14 |
| HEAVE prefix | 91716.9952 | ≤5.6844e-14 |
| HEAVE fixed cold | 305491.7689 | ≤5.6844e-14 |

每个EXACT样本的15个实际递推factor P均不满足Cholesky正定前提；固定generic BLASFEO将非正pivot置0，能够产生有限但错误的凝聚H。cond_ric0使用直接对称乘法，与独立参考一致；GN两路径均≤8.5266e-14。动力学映射误差约机器精度。原逐元素矩阵门`1e-9+2e-12*max(1,abs(reference))`全部通过，最大ratio=6.76896e-5，见`curvature_strict_gate.log`。另保留§18先登记的maxabs门结果，未用它替代原严格门。

这给出了EXACT旧路径的具体数学前提错误及最小凝聚修复；不推导所有SQP/非凸问题都解决。三臂合法同样本zero-solve preflight均6/6通过，完整Lagrangian+LM对actual H最大误差2.2737367544323206e-13、stationarity误差1.715909352205962e-16。`preflight/evaluation.json`分别保存regularization前H和后H，不能拿投影后H冒充原NLP Hessian。

### E3. 原固定请求、history与精度试验

下表时间为完整请求，包含初始化/全部attempt/candidate validation；cold/reset初值及同臂末态逐位一致，跨臂不要求输出逐位相同。原previous_control、sequence/epoch/time、x0/deck/provenance不变。raw非0没有candidate，prefix失败即target NOT_REACHED。

| 臂 | 固定ROLL fresh/reset raw、SQP、完整秒数 | 原ROLL正常策略 | 冻结HEAVE fresh/reset/normal |
| --- | --- | --- | --- |
| EXACT0/NO_REG | 0/0；6；.013286/.012345 | prefix0/1与warm target均raw0；target .021062 s | 均raw0；cold9；.017839/.017521；warm .011969 s |
| PROJECT | 0/0；7；.016331/.016002 | prefix0有效；prefix1 cold raw4；target未到达 | 均raw0；cold9；.019809/.019761；warm .017347 s |
| PROJECT精度臂 | 0/0；12；.026919/.026564 | prefix0有效；prefix1 cold raw4；target未到达 | 均raw0；cold9；.020134/.020156；warm .012275 s |

EXACT0 ROLL fresh KKT=3.59419e-12，HEAVE fresh KKT=3.18293e-10；自身HEAVE相邻warm/fresh-cold及warm/reset/失败清history门通过。PROJECT固定cold成功不能替代原normal sequence验收。

PROJECT prefix0 thrust相对EXACT0差=-5.78104302e-8，超过原history匹配1e-8，故prefix1正确RESET_COLD。其第一QP raw status2/MINSTEP、acados映射3，NLP raw4；stat=872.7966964962、ineq=7.7893123264。未修改history门或强制warm。精度臂虽将prefix0 stationarity由2.33822e-9降到1.83198e-12，thrust差仍=-5.81399489e-8；prefix1仍raw4/QP MINSTEP，**精度假设未能解决阻塞**，停止容差搜索。cost差极小不能证明控制逐位相同，comp仍约5.35e-9。所有失败日志保留。

### E4. A-ATT负曲率与PROJECT独立核验

EXACT0 A-ATT首QP raw4，失败不推进plant。实际primal初末逐位相同、pi/lam=0，821个不等式严格内点；原H完整最小特征值=-22.7029215759，固定delta-z0动力学80维切空间最小值=-1.09519207445，存在两个负方向。原canonical H+LM最大误差2.84217e-13，A/B误差0；两符号有限步保持线性不等式可行。这证明该QP目标非凸，不声称重建了IPM全部barrier内部机制。

原A-ATT H/A/B经独立pinned PROJECT API零次solve，再与NumPy `V diag(max(lambda,1e-4)) V^T`按原逐元素门核验：max误差1.59162e-12、最大ratio=.000561109；投影后完整H min≈1e-4、动力学切空间min=.00565463897。A/B/梯度/约束/primal-dual不变，真实enum2、callback和epsilon1e-4留证于`aatt_reference/`及各臂preflight。PROJECT只改QP近似，没有改NLP目标或物理验收，但不保证所有SQP路径成功。

### E5. 原六场景、消融、实际状态及耗时

三臂五个原可行场景均完成原3/3周期（仅.15s）；INFEASIBLE均由独立证书拒绝且0次backend。FULL/A-CP/A-PRED均原2/2周期；EXACT0 A-ATT首请求失败0/2，PROJECT/精度臂A-ATT均2/2。各步只应用VALIDATED_CANDIDATE.u0，原独立C++ RK4/state_after核验通过，失败没有假命令或继续plant。完整每周期attempt/plant证据在各臂LastTest.log，已解析到`actual_results_final.json`。

以下为PROJECT五个3周期episode的**实际最后plant状态**与完整请求耗时；成功率仅fixture完成率5/5，不是着陆成功率或统计概率。

| 场景 | 实际XY误差m | 实际最小gap m | 实际相对法向速度绝对值m/s | solve mean/P95/max ms |
| --- | ---: | ---: | ---: | --- |
| STATIC | 8.723e-7 | .0243321 | .0374889 | 12.292/12.354/12.357 |
| TRANSLATION | 8.723e-7 | .0243321 | .0374889 | 13.545/15.727/16.104 |
| HEAVE | 8.695e-7 | .0243319 | .0374892 | 13.413/15.560/15.938 |
| ROLLPITCH | .00177223 | .0231191 | .0441732 | 13.017/13.367/13.391 |
| COMBINED | .00113986 | .0235746 | .0417317 | 12.466/13.126/13.236 |

这些实际gap仍约2.3–2.4cm，不能称触地。日志`terminal_vt/terminal_att/terminal_rate`来自**实际最后plant状态**，`max_J/max_E/max_vsep`为各周期实际state-before/applied-u及最后实际状态计算的代理最大值：PROJECT ROLLPITCH实际最后切向速度=.01213249m/s、姿态误差=.00707812rad、相对角速度=.04055567rad/s，实际执行状态计算的最大J=.06781187N·s/E=.00119161J/vsep=.00606245m/s。它们仍不是实际碰撞/反弹测量。每周期另存`predicted_terminal_*`，才是候选预测末态，不能用来替代上述实际末态。原nominal离散path最大违规为0或机器精度；尚无连续plant子步违规/实际接触记录。PROJECT A-PRED完整请求最大125.853ms、精度臂229.611ms，虽低于原1s开发门，**不满足由此宣称50ms实时性**。本轮无冻结baseline完整时段对照、真实触地成功率或实测反弹统计。

### E6. 全回归、基础设施失败与保护

| 分组 | EXACT0/NO_REG | PROJECT | PROJECT精度臂 |
| --- | ---: | ---: | ---: |
| landing/generated GTest（不含legacy） | 30/31 | 29/31 | 29/31 |
| Python数学/配置/输入/诊断 | 45/45 | 47/47 | 48/48 |
| landing CTest | 12/13 | 11/13 | 11/13 |
| 含legacy/scalar的原包装 | 14/15，exit8 | 13/15，exit8 | 13/15，exit8 |

EXACT0唯一GTest失败为原AblationSwitchesAreFiniteOrExplicitlyFail；PROJECT两臂失败为原fixed sequence replay与cycle2 gate。所有必要门保持默认启用，无skip/WILL_FAIL/删除失败测试。安全审计后新建隔离colcon，29份XML实际487/487 GTest、29/29 CTest，colcon516是包装合计；另ownership70/70、1/1，与包级有重叠不累加为独立实验。共同真实scalar与legacy原1case重复单列，不抵消landing失败。已有unused-parameter警告未夹带修复。

PROJECT第一次preflight投影测试误传actual-reference给本就执行相减的helper，形成重复相减假失败；仅修正调用后原严格门通过。一次直接复跑漏带LD_LIBRARY_PATH，两个Python目标找不到libacados；随后完整环境`project_preflight_final`6/6通过。原两次失败日志/XML均保留，没有覆写数值失败或用预期失败标志改判。精度臂runtime字段强制必填，不能因整段证据缺失而跳过派生容差门。

保护以本轮before和历史最初基线比较：四protected dirty/index文件、all-index、allowlist外内容/mode、历史untracked、三个旧RUN完整证据、原固定输入、默认config/数学模型/轨迹/runner均保持。最终检查与源码/文档/hash索引见`protection_comparison_documents_verified.json`和`evidence_summary.json`，分层汇总`actual_results_final.json`保留三臂原结果；最初两臂`actual_results.json`不覆盖。未stage/commit/push，未启动SITL/ROS控制节点或实际接触。

### E7. 当前剩余阻塞与下一实现

数值阻塞已缩小为：EXACT0保留正确固定history路径但A-ATT存在非凸QP；全程PROJECT修复A-ATT却改变原prefix路径，精度收紧未消除该影响。下一实现为**统一的实际动力学可行方向曲率触发PROJECT**，不能按scenario/variant或失败次数择优混用：在每个真实SQP callback读取当次H/A/B、固定delta-z0构造THT；正曲率分支不写QP，非正曲率分支调用已独立验证的PROJECT；异常必须fail-closed、清history且无candidate。新adapter需要独立预注册、零次solve参考/逐位不变门、每callback曲率/触发证据，以及同一配置完整原固定请求/六场景/消融/lifecycle/时间资格化，尚未实现或宣称通过。不再盲搜tol/LM/初值。

该门通过后继续独立**固定绝对终端时刻的完整1s离线演练**。固定DISCRETE F已编入dt=.05，不能只用update_time_steps缩dt；pinned生成API允许区间数20→1且每步仍.05，可另建shrinking-horizon adapter并逐维资格化，不重写原3周期fixture。独立连续ODE plant和actual末态/区间内约束评价仍待实现；pre-impact envelope到达不等于接触/反弹实测。

同时仍未完成可信预测校准、完整Contact-Feasible Window、WAIT/COMMIT/RECOVER/ABORT联动、冻结baseline完整实验对照及真实PX4接口/执行动力学。参考held-out报告10/10 NOT_CALIBRATED、可信时域0s不得改称安全概率或再作pristine测试数据。Ground Truth仅允许显式合成输入和独立评价，不流入在线控制。`U_terminal^qual=EMPTY`及真实实验禁令不变，GOAL继续。

## 历史结论D：GN / EXACT Hessian 单因素独立资格化（RUN 20261010_232640）

**独立配置：`TERMINAL_NMPC_EXACT_HESSIAN_QUALIFICATION_FAIL`；默认基线：`TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED`。** 比较有效，EXACT真实生成、链接和完整Hessian核验通过，但固定请求、正常prefix及必要闭环门失败。本轮完成implementation plan §17的独立资格化，不迁移默认GN，不stage/commit/push，不启动SITL/PX4/Gazebo。下方C节为初始绑定修复的历史结果，B节为更早诊断；两者均不替代本轮数值结果。

### D1. 输入、模型、选项和运行身份

本轮证据根目录：`build/terminal_nmpc_hessian_qualification_20261010_232640/`。同一真实checkout、branch=`feature/predictive-landing-window`、HEAD=`938943a70b11ba569341f5809e6c9a7b82c88e7e`。独立两臂均为NH0=39/nbx0=14/lam0=106，原模型、cost/constraints、scales/epsilon、场景/周期、cold/warm构造及candidate门不变。完整生成JSON比较仅有效`solver_options.hessian_approx`不同；输出路径差异单独排除。公共数学generated C逐字节相同，未把NH0=0旧产物当GN比较臂。

| 身份 | SHA256 |
| --- | --- |
| 原ROLLPITCH binary（只读原schema） | `25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250` |
| 新冻结HEAVE binary | `5964302df152a83d0550f0533aa755933bf7120468e91b81387ba6e3849e08a4` |
| 已验证GN prefix末态样本 | `5ade61c544cda7cb9e300ed9f08ea69276c29b9d991d4289fe8dce4b2bc6f283` |
| 默认config（未改） | `13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466` |
| GN库（与上一绑定修复版逐字节相同） | `fdcd58619246261a33cbd30039da7d96469b734ca7508199c1e0f0724d66814c` |
| EXACT独立库 | `081ffd7ec24fdda0eb8b41ca5e3320f73e16d40059ce9c83ca276f746614670c` |

HEAVE在任何EXACT求解之前，按原adjacent测试组装，用既有GN成功prefix的真实candidate和独立C++ RK4推进，再在fresh-cold backend调用前保存request/实际initialization。capture重现warm raw0、cold raw4；完整来源见`inputs/HEAVE_prefix*.json`、`HEAVE_warm.json`、`HEAVE_fresh_cold.json`、`heave_cycle1.bin(.json)`、`frozen_inputs.json`。未制造新状态或搜索参数。原ROLLPITCH previous_control/deck/epoch/time/provenance未改；原snapshot保存的旧28维dual未导入当前106维backend。

同一canonical generator新增`--hessian-approx`，省略仍GN。生成、C++构建、运行进程分别位于`gn/`与`exact/`；每次replay/evaluation的dladdr及最终三种二进制的ldd/readelf均指向本臂`generated/landing/libacados_ocp_solver_terminal_landing.so`，见`runtime_linkage.json`。CasADi3.6.7/acados固定commit不变；模式派生的cost/dynamics/constraints exact回调真实绑定，没有只改JSON或改第三方生成C。

### D2. 运行前数学与完整实际Hessian门

两臂各6/6 preflight CTest通过，先于本轮比较求解。覆盖原值/Jacobian/有限差分、初始runtime绑定、完整配置不变性，以及同一真实已验证prefix末态primal/dual的独立evaluation。evaluation的NLP/QP solve与iterate update均为0，输入逐位不变；其样本合法性由已落盘raw0结果和独立candidate validator证明，不把“未solve”的raw=-1当作raw0。

| 同样本实际矩阵/梯度 | GN | EXACT |
| --- | ---: | ---: |
| QP Hessian最大绝对误差 | 2.2737367544323206e-13 | 2.2737367544323206e-13 |
| 完整stationarity最大绝对误差 | 1.715909352205962e-16 | 1.715909352205962e-16 |
| 完整Hessian最小特征值 | 4.999999722273042e-8 | -0.0053968830858842215 |
| dynamics可行切空间投影最小特征值 | 0.005590477143658394 | 0.005590842088232919 |
| stage状态Q块最小特征值 | 4.9999995927724726e-8 | -0.005391916095572904 |
| terminal Q最小特征值 | 9.999999546850095e-7 | -7.958913949721585e-6 |

GN核对GN+LM；EXACT核对cost、20段dynamics、初始path39、中间path39、terminal42的完整Lagrangian Hessian+LM，使用真实upper-minus-lower乘子顺序/符号。stage LM=.05×1e-6 I18、terminal LM=1e-6 I14；完整374维空间后投影到80维，不换成reduced LM*I。原矩阵/梯度/切空间阈值全部保留。EXACT非正定是实际结果，不为通过而调整正则化或特征值。

`preflight/hessian_contract_*.json/.npz`保存完整矩阵、分stage误差/曲率和runtime模式。固定失败请求的独立末态evaluation及完整stationarity同样通过各臂最终Python回归；不覆盖原raw/cache，不写回正常solver，也不续算失败iterate。

### D3. 固定输入、共同cold初始化与正常策略

下表残差为**原backend缓存res_stat**；MAXITER为cache99/out100，不能混称同一时刻。完整时间含candidate validation，正常策略含所有attempt。每臂fresh/reset的z/u/pi/lam/params与数值末态逐位一致；同请求两臂cold初始化逐位相同。每种独立cold/reset只按协议运行一次；后续完整suite为另列回归复现，不是救援搜索。

| 请求/臂 | fresh / reset raw | SQP / 最后QP迭代 | 缓存res_stat | fresh / reset完整秒数 | 正常策略 |
| --- | --- | --- | ---: | --- | --- |
| 原ROLLPITCH / GN | 2 / 2 | 100 / 7 | 3.9689201949133501e-6 | .175767836 / .173505213 | 两个prefix有效；warm2→cold2，无candidate；.348525553s |
| 原ROLLPITCH / EXACT | 2 / 2 | 100 / 7 | .15657729694596439 | .188405433 / .188095601 | prefix0 raw2、res_stat=.16115803088336902；后续prefix/target未到达 |
| 冻结HEAVE / GN | 4 / 4 | 1 / 57 | 748.92606164565939 | .021590459 / .021397966 | prefix有效，target warm raw0/SQP72、candidate有效；.111856052s |
| 冻结HEAVE / EXACT | 2 / 2 | 100 / 6 | .0012931823787638123 | .162313015 / .173060929 | prefix0 raw2、res_stat=.00073855406915577116；target未到达 |

所有表中非零raw均无candidate。GN固定ROLLPITCH normal warm残差3.6041610539522262e-6，reset残差3.9689201949133501e-6。EXACT没有伪造history强制warm；`normal_policy_not_reached.json`解释其replay exit1，独立cold结果仍完整保留。GN replay exit0只表示采集结束，不代表原ROLLPITCH收敛。normal策略可能由本臂不同prefix而改变初始化，严格单因素因果对照来自独立cold组。

HEAVE QP状态的两种编码需分开：pinned HPIPM `MIN_STEP=2`为getter中的raw memory status；acados映射为`ACADOS_MINSTEP=3`并写入SQP statistics/打印日志。这不是两次不同失败。JSON明确各自namespace。raw4的四残差为`[748.92606164565939,2.220446049250313e-16,6.6424474025474893,0]`；EXACT冻结HEAVE虽不再以该次raw4退出，但仍raw2，因此**未解决HEAVE必要门**。QP早退iterate索引缺失标null/UNAVAILABLE，未套用cache99/out100。

各臂自己的HEAVE adjacent回归另列：GN warm raw0而自身fresh-cold raw4，失败；EXACT自己的prefix raw2，无法生成合法相邻request，warm/fresh-cold为NOT_REACHED，测试失败。见各臂`standalone/heave_adjacent_*/`，不以冻结输入组代替自身回归。

### D4. 正常六场景、实际plant与消融

| 原reference场景 | GN实际应用周期 | EXACT实际应用周期 |
| --- | --- | --- |
| SYN_STATIC | 3/3，通过 | 0/3，首请求raw2 |
| SYN_TRANSLATION | 3/3，通过 | 0/3，首请求raw2 |
| SYN_HEAVE | 3/3，通过 | 0/3，首请求raw2 |
| SYN_ROLLPITCH | 2/3，第三请求失败 | 0/3，首请求raw2 |
| SYN_COMBINED | 3/3，通过 | 0/3，首请求raw2 |
| SYN_INFEASIBLE | 独立证书通过，0次backend | 独立证书通过，0次backend |

失败episode立即停止推进，其他独立场景继续；没有把reference改为2周期来造PASS。只应用本臂VALIDATED_CANDIDATE.u0，独立C++ RK4核对每步state_after与最终实际state；完整`plant_cycle_evidence`、`backend_attempt_evidence`与原statistics保存在各臂`standalone/Testing/Temporary/LastTest.log`及`*_ctest_final.log`。EXACT可行场景的最后实际state仍为初始state，不是预测terminal或一次“成功着陆”。

原消融的2周期协议不变：GN FULL、A-CP、A-ATT各2周期成功；A-PRED应用1周期后因raw负support gap拒绝candidate，原“有限成功或明确失败”契约通过但不是闭环成功。EXACT FULL/A-CP/A-PRED/A-ATT全部0周期，完整消融测试失败（FULL必要门未通过）；各分支实际raw/残差/QP状态保留在`actual_results.json`的episodes和完整日志，不把A-PRED允许明确失败解释为整体PASS。

### D5. 分层全回归与诊断基础设施修正

| 当前构建分组 | GN | EXACT |
| --- | ---: | ---: |
| landing/generated GTest（不含legacy） | 27/31 PASS，4失败 | 17/31 PASS，14失败 |
| Python数学/配置/输入/诊断 | 44/44 PASS | 44/44 PASS |
| landing适用CTest（排除legacy和scalar包装） | 10/13 PASS | 10/13 PASS |
| CTest原始包装 | 12/15 PASS，exit8 | 12/15 PASS，exit8 |

三个失败包装均为solver-contract、原固定request promotion、closed-loop，但两臂失败GTest数量/场景不同，不能由相同包装数量推断性能相同。共同包级在**本RUN新建**colcon build/test/test-result：29份GTest XML实际487/487，CTest XML实际29/29；`516`为487+29包装合计，未复用历史计数。ContactRelativeState、TerminalNominalModel、两个Relative MPC、ownership安全项均包含。额外ROS-free ownership为70/70 GTest、1/1 CTest；与包级同测试有重叠，不额外加成独立用例。共同真实scalar smoke通过；legacy原NH0=0 binary的1个case分别重复1/1通过，单列保留，不覆盖GN或EXACT失败。无skip/WILL_FAIL/禁用必要门。

初次两臂完整suite各11/15包装通过；两处诊断fixture错误随后作最小修正并各完整重跑一次，初次日志和XML在`initial_suite_archive/`保留：

- GN HEAVE在首QP早退时实际bound dual为0，旧“bound gradient必须>1e-5”的断言不适用。改为与真实upper-minus-lower bound乘子逐项一致，完整stationarity阈值不变。
- 旧reduced-cost adjoint恒等式将非零dynamics defect的失败multiple-shooting iterate与另一条严格rollout比较。EXACT原prefix/cold误差比2.828/11.445均保留；只读导数核验改为**同一严格canonical rollout的两种独立求导**，实际失败iterate的backend/full Lagrangian核验仍在原iterate做。未重新初始化solver、未放宽1e-9矩阵门，原off-manifold比较仍写入报告/矩阵archive。

最终两臂44/44 Python通过，而原求解/闭环GTest失败完全保留。另一次汇总脚本因JUnit `system-out`截断长JSON而exit1，改读已落盘完整LastTest.log后收集成功；没有因此追加solver调用。构建保留原`terminal_contact_stabilization.cpp` unused-parameter警告，不改范围外源码。

### D6. 保护、证据与唯一下一任务

原24项allowlist不扩张；最终以`protection_comparison_documents_final.json`核对本轮before和原始protection基线，涵盖四protected文件、all-index、allowlist外内容/mode、原有untracked、旧RUN完整文件、默认config/模型/场景和两份固定snapshot。命令/退出码/elapsed/log hash在每个`*.result.json`；`actual_results.json`保留原始分层采集，`evidence_summary.json`记录最终索引、保护和文档hash。`git diff --check`及cached检查另存证据；不删除旧失败、不重设基线、不暂存/提交/push。

**唯一下一任务：EXACT 首请求不收敛的部分凝聚曲率前提资格化。** 以本轮原SYN_STATIC/原ROLLPITCH首prefix raw2证据及固定cold request为锚点，核对pinned `qp_solver_cond_ric_alg=1`（condensing factorize）、`qp_solver_ric_alg=0`（QP classical Riccati）和`NO_REGULARIZE`在完整/状态Q非正定但投影正定时的实际前提；必须从真实已记录QP矩阵与固定源码证明差异，不能仅由preflight负特征值宣称已找到因果根因。后续任何condensing单因素配置实验需要独立预注册/授权；本轮不执行、不调整LM/globalization/容差/初始化，不扩大搜索。

这次不是EXACT默认迁移入口，也不追认GN成功。实际组合动力学、PX4 ownership/interface及动态下降/contact均未资格化，`U_terminal^qual=EMPTY`。原完整请求1s门没有被放宽，且不构成50ms实时性证明。本轮结束后停止。

## 历史结论C：2026-10-10 初始 path39 绑定修复与同输入资格化

**`TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED`**。**初始约束缺口已修复，数值收敛仍未解决。** 本轮按implementation plan §16完成最小绑定修复、历史重现、原请求同输入对照、修复版闭环及全回归；未更改GAUSS_NEWTON或其他数值设置，未提交。下方B1–B8是修复前的历史诊断，不能用其NH0=0、旧计数或旧candidate当作本轮结果。

### C1. 六类验收结论与证据位置

| 验收项 | 本轮结论 | 直接依据 |
| --- | --- | --- |
| Initial constraint binding | **PASS** | nh0=39、nbx0=14、lam0=106；实际callback/Jacobian/上下界 |
| Same-input / math / layout qualification | **PASS** | 原binary身份、cold确定性、h0数值/导数、完整374维KKT布局 |
| Original fixed-request convergence | **FAIL** | 正常warm/reset两次raw2，candidate为空 |
| Repaired closed-loop reference | **FAIL** | SYN_ROLLPITCH第3请求不收敛，仅应用2/3周期 |
| Regression / protection | **FAIL / PASS** | HEAVE相邻请求fresh-cold raw4；scope/protected与旧证据保持 |
| Overall readiness | **BLOCKED** | 必要收敛/回归门未通过，不创建完成提交 |

真实checkout与HEAD仍为 `/home/j/ws_aruco_landing`、`feature/predictive-landing-window`、`938943a70b11ba569341f5809e6c9a7b82c88e7e`。本轮所有新证据在：

```text
RUN=build/terminal_nmpc_initial_constraint_binding_20261010_222641
$RUN/evidence_summary.json                   # 最终源码、范围、hash、命令及结果索引
$RUN/actual_results.json                     # 从本轮日志/XML独立提取的分层结果
$RUN/legacy_replay/                          # 只读旧库运行，原bitwise断言保留
$RUN/legacy_stationarity/                    # 旧backend失败与真实旧布局
$RUN/replay/original_snapshot_roundtrip.bin   # 原schema/原字节的本RUN副本
$RUN/replay/CURRENT_*.json                    # 修复版正常solve，原固定输入序列
$RUN/replay/B_reset_cold.json
$RUN/replay/C_fresh_cold.json
$RUN/replay/*_difference.json                # 新旧前缀逐字段差异
$RUN/replay/*_final_backend.json             # 同一末态独立零次solve求值
$RUN/stationarity_report.json / .npz
$RUN/ctest_final.xml / ctest_final.log
$RUN/colcon_build/aruco_precision_landing_cpp/test_results/
```

原snapshot SHA256仍为 `25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250`，新副本逐字节相同；config SHA256仍为 `13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466`。新landing库SHA256=`fdcd58619246261a33cbd30039da7d96469b734ca7508199c1e0f0724d66814c`，`dladdr`指向本RUN，不是旧库。旧convergence/stationarity目录所有文件、符号链接、mode和hash均按开始快照保护。

### C2. 最小绑定与数学/运行时验证

唯一canonical generator新增 `model.con_h_expr_0=path_margins` 与 `lh_0=lh.copy()` / `uh_0=uh.copy()`。复用同一39维表达式，不复制公式；仅经canonical codegen重建。生成JSON除初始表达式/nh0/上下界及输出目录外无变化，**16份共有dynamics/cost/path/terminal C源文件逐字节相同**，仅增加h0及其Jacobian两份C文件。物理定义未改，但backend实际覆盖由缺失变为存在，两个backend问题不称为完全相同。

| 节点 | 修复前 nh / nbx / lam | 修复后 nh / nbx / lam |
| --- | --- | --- |
| 0 | 0 / 14 / 28 | **39 / 14 / 106** |
| 1–19 | 39 / 0 / 78 | 39 / 0 / 78 |
| 20 | 42 / 0 / 84 | 42 / 0 / 84 |

无新增state/control/slack。运行时读取固定acados BGH dims/model，核验stage0实际函数/Jacobian指针就是capsule初始callback，idxb为实际[u4,z14]内的z0索引；不是只查JSON或字符串。经backend实际存储callback调用generated C，h0与canonical CasADi、原path39、既有C++ reference满足原1e-9值/Jacobian门。generated-C有限差分最大容差比为 **5.3003326524781965e-5 < 1**，未放宽预注册容差。

确定性求值fixture包括正常u0=a0、thrust幅值合法而slew=3.3N（超过冻结3N）以及thrust=31N（超过冻结30N）。验证幅值取u0而非memory；slew为u0-a0，a0来自原request.previous_control，Jacobian两侧符号正确。FULL/A-CP/A-PRED/A-ATT保持原语义，A-ATT没有关闭初始/path约束；这些fixture不改变六场景且未用于额外求解搜索。

### C3. 历史重现与修复版同输入重放分别成立

LEGACY：修复前先用旧artifact复现NH0覆盖FAIL（1项），旧prefix/candidate/目标初始化原bitwise断言通过，正常target仍warm/cold raw2。旧GTest断言保留在显式legacy分类，由只读旧二进制运行；**历史收敛仍FAIL**，复现成功不计当前promotion。

REPAIRED：从原binary读取请求；x0、previous_control、全部deck节点、物理参数、variant、epoch、sequence、时间/provenance与原编码不变。原schema28维dual保留在只读snapshot，未截断/补零/导入106维新backend。新旧cold可比较的z/u/runtime参数逐位相同；同版本fresh/reset完整primal/dual初始化、末态、raw、cost和statistics逐位相同，实际dual维数分别记录。

| 原前缀 | 新旧全z/u最大差 | 新u0与下一原请求previous_control最大差 | 原warm eligibility实际结果 |
| --- | --- | --- | --- |
| prefix0 | 1.3002418697283247e-8 | 1.0120878357611218e-8 > 1e-8 | prefix1自然RESET_COLD |
| prefix1 | 6.563460885899985e-11 | 1.0107470416187425e-12 <= 1e-8 | target自然EXISTING_WARM |

新旧prefix均有完整有效candidate，另保存修复版完整validator结果及z/u/cost逐字段差异。没有为恢复warm修改原previous_control，也未强制跨版本输出逐位相同。该组是固定输入序列重放，**不是新闭环**。

### C4. 原固定请求真实失败与完整KKT

| 求解入口/attempt | raw | SQP / QP累计 | 缓存res_stat | 末态重算res_stat | backend秒 | attempt结束请求累计秒 |
| --- | --- | --- | --- | --- | --- | --- |
| 原target fresh-cold | 2 | 100 / 704 | 3.968920194913350e-6 | 3.616266604777874e-6 | 0.175440554 | 0.175587249 |
| 原target reset-cold | 2 | 100 / 704 | 3.968920194913350e-6 | 3.616266604777874e-6 | 0.170864999 | 0.170980038 |
| 正常solve warm | 2 | 100 / 701 | 3.604161053952226e-6 | 3.283900011211149e-6 | 0.173400810 | 0.173462140 |
| 正常solve fallback cold | 2 | 100 / 704 | 3.968920194913350e-6 | 3.616266604777874e-6 | 0.174699662 | 0.348292669 |

fresh/reset完整请求分别0.175596495/0.170988751s。原target正常solve完整请求 **0.348333290s**，semantic=`NOT_CONVERGED`、candidate=null。warm缓存四残差为 `[3.604161053952226e-6,1.110223024625157e-16,0,1.049210302449829e-14]`，cold为 `[3.968920194913350e-6,2.220446049250313e-16,0,1.049209848492454e-14]`。时间门虽通过，raw/KKT门失败，不能promotion。

实际lam0顺序由固定BGH源码、idxb与runtime共同验证为 `[lb_z0(14),lh0(39),ub_z0(14),uh0(39)]`。完整374维stationarity使用新增path乘子真实值，包含初始固定状态/control-memory、20段动力学、terminal及正确dt；未假定新增乘子为0。六份末态完整梯度与同iterate backend最大绝对误差 **2.7030567649234915e-15**，原数值一致性门与实际GN+LM矩阵门全部通过。当前正常target最大分量仍在terminal `v_G_z`，完整warm/cold为3.283900011224138e-6 / 3.616266604820464e-6。

raw2缓存仍属于iterate99，实际输出和独立求值属于100；原四残差/统计/raw全部保留，未用更小末态重算覆盖。独立求值capsule0次NLP/QP solve且primal/dual逐位未变。复用的exact导数矩阵只是诊断，**未配置、生成或运行EXACT solver**。

### C5. 修复版闭环与实际plant

| 原reference | 当前结果 | 实际应用/计划周期 | 实际推进秒 | 最后实际gap m | 最大完整请求秒 |
| --- | --- | --- | --- | --- | --- |
| SYN_STATIC | PASS | 3/3 | 0.15 | 0.02433213096168921 | 0.147481410 |
| SYN_TRANSLATION | PASS | 3/3 | 0.15 | 0.02433213096168124 | 0.339796924 |
| SYN_HEAVE | PASS | 3/3 | 0.15 | 0.02433190852554874 | 0.125678784 |
| SYN_ROLLPITCH | **FAIL** | 2/3 | 0.10 | 0.02540572854103120 | 0.349447872 |
| SYN_COMBINED | PASS | 3/3 | 0.15 | 0.02357458100620008 | 0.338222724 |
| SYN_INFEASIBLE | PASS：证书拒绝 | 0 | 0 | 0.03 | 未调用backend |

所有实际应用控制均为修复版VALIDATED_CANDIDATE.u0，独立C++ RK4与state_after及最后实际状态核对通过，预测terminal另报。ROLLPITCH失败后无candidate/假命令/plant推进；其新闭环第3请求相对原固定请求的state最大差8.951802493717409e-11、memory最大差7.435636106833954e-9，**即使差异很小也不是同一输入**，两组证据没有互相替代。

四个成功reference仅0.15s短时nominal离线证据，不是完整降落、触地或实时控制资格化。A-CP与A-ATT各2周期有限成功；A-PRED实际应用1/2周期，下一candidate因**raw negative support gap**被拒绝，而不是本轮首周期MAXITER。消融“有限或明确失败”契约通过，不代表A-PRED闭环成功或FULL优越性证明。

另一个当前必要回归仍FAIL：`HeaveAdjacentWarmAndFreshColdHaveSameSolveSemantics` 中，同一相邻请求warm raw0/VALIDATED_CANDIDATE，但fresh-cold **raw4/SOLVER_FAILURE**（QP status3，SQP iteration1、QP iteration57）。本轮保留该门与失败证据，不以HEAVE正常闭环PASS覆盖cold失败，不将它推断成不可行证书。

### C6. 本轮全回归独立计数

| 层级 | 本轮结果 |
| --- | --- |
| generated C/reference/导数 GTest | 7/7 PASS |
| 当前solver/trajectory/snapshot/history/runtime GTest | 17/18 PASS；HEAVE cold 1 FAIL |
| 原固定请求promotion GTest | 0/1；FAIL |
| 当前closed-loop GTest | 3/4 PASS；完整reference 1 FAIL |
| **当前standalone GTest合计** | **27/30 PASS，3 FAIL** |
| Python symbolic / landing / initial / same-input / stationarity | **7+8+5+5+5=30/30 PASS** |
| real acados scalar smoke | PASS，独立非GTest目标 |
| **当前standalone CTest** | **7/10 PASS，3 FAIL** |
| 显式LEGACY REPRODUCTION | 1/1 GTest，1/1 CTest；不计当前收敛成功 |
| standalone CTest原始总包装 | **8/11 PASS，3 FAIL，exit8，0 skipped** |
| 新RUN隔离colcon build/test/test-result | 全部exit0 |
| 新29份包级GTest XML | **487/487 PASS，0 errors/failures/skipped** |
| 包级CTest包装 | **29/29 PASS** |
| colcon原始包装汇总 | **516=487+29**，不是516个独立GTest |

29个安全目标、30份C++测试源码hash与原已审计集合一致，已重新扫描无process-launch调用。包含ContactRelativeState、TerminalNominalModel及两个Relative MPC测试。构建只保留范围外既有unused-parameter warning，未顺手修改。

首次当前CTest的两项测试衔接错误已修复：共有生成C文件数量不再手算，改为严格文件集合/逐字节验证，仅允许新增指定h0两文件；A-PRED明确失败断言检查实际失败周期，不要求历史失败位置永久是首周期。没有放宽数值门、skip、WILL_FAIL或过滤当前必要门。第一次运行的`ctest.log/standalone_ctest.xml`和最终`ctest_final.log/.xml`分别保留。一次手动runtime测试缺LD_LIBRARY_PATH的exit127日志也保留；最终按固定环境的完整CTest中两项runtime测试通过。

### C7. 源码交付、保护与停止

本轮实际源码修改仅canonical landing generator、offline CMake/replay/snapshot.hpp/.cpp/solver_test/closed_loop_test/test_landing_contract.py（8项）；没有修改production solver/controller/window/ownership、canonical数学模型、config、场景或第三方。另同步本结果、implementation plan、SYSTEM_OVERVIEW、NEXT_DEVELOPMENT_PLAN、构建指南、root/package README（7项）。这些是在已有未提交NMPC工作基础上的本轮变化，不把既有24项allowlist全部声称为本轮新增。

开始与结束均比较本轮快照及原始protection基线，不重设基线：899个范围外文件内容/mode及index、四项protected内容/mode/index/status、旧两个RUN全部证据和原snapshot保持不变；全部untracked纳入审计。最终结果与git diff/cached diff、源码/链接检查见`evidence_summary.json`及`protection_comparison_documents_final.json`，未通过门不stage/commit/push，历史staged HIGH_SPEED仍独立保留。

**唯一下一任务：implementation plan §15.8 的独立GAUSS_NEWTON / EXACT Hessian资格化。** 后续须以本轮已通过的NH0=39绑定为两臂共同基础，保持原固定请求/场景和其他数值配置，对原请求、正常闭环及本轮HEAVE cold失败分别验收；不能把未来新配置成功追认历史GN成功。本轮在文档/证据收口后停止，EXACT solver、SITL/PX4/Gazebo、rate/thrust发布、calibration/held-out及动态下降/contact均未执行。

```text
COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
TERMINAL_PX4_INTERFACE_NOT_QUALIFIED
DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED
U_terminal^qual = EMPTY
```

## 历史记录：修复前完整 stationarity / 曲率诊断（2026-10-10，B1–B8）

**`TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED`**。本轮完成残差时刻诊断修正、末态 primal/dual 采集、完整 KKT 与曲率分解及回归，**没有消除固定 cycle-2 收敛阻塞**。另发现初始节点 `NH0=0` 的 path39 约束接线缺口；已建立严格失败回归，但本轮未补接，不能写成实现缺陷已修复。没有修改初始化策略、数学表达或 backend 配置，没有完成提交。

### B1. 本轮证据与实际加载来源

真实 checkout `/home/j/ws_aruco_landing`，branch=`feature/predictive-landing-window`，HEAD=`938943a70b11ba569341f5809e6c9a7b82c88e7e`。唯一新证据目录：

```text
RUN=build/terminal_nmpc_stationarity_20261010
$RUN/evidence_summary.json                # 结束源码/生成物/库/测试/命令索引
$RUN/stationarity_report.json             # 完整向量、各stage/组和曲率分解
$RUN/stationarity_report.npz              # 完整/投影矩阵与主导方向
$RUN/replay/CURRENT_*.json                # 原始正常策略结果先落盘
$RUN/replay/*_final_backend.json          # 独立零次solve末态求值，另存
$RUN/standalone/Testing/Temporary/LastTest.log
$RUN/standalone_ctest.xml
$RUN/colcon_build/aruco_precision_landing_cpp/test_results/
```

同一24项 allowlist，旧 RUN/依赖只读。新 RUN 重新生成 math/landing/scalar smoke 并构建；`dladdr` 确认实际 landing 库位于新 RUN。原 snapshot SHA256=`25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250`；config=`13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466`；canonical generator=`a7ec8c88aae69384d3be0b35ce73e7bd8659b6efdc2e59d3f4fd70d196bf4917`；新 landing shared library=`38251b2de46e19a23817b1149707b6d8083cb3709aa4e4a2c698659f9816b288`。本轮没有再修改默认 FULL `[0,0]`。全部生成 C/header/JSON/library、固定 acados 源码与实际链接库 hash 见索引。

### B2. residual 与 iterate 错位已证实并修正诊断

固定 acados `ocp_nlp_sqp.c`、本轮生成 C 与实际 typed options 三者确认 `eval_residual_at_max_iter=false`。第100次更新后跳过重新线性化：原缓存四残差属于 **iterate99**，实际输出 z/u/pi/lam 属于 **iterate100**。statistics 第100行四残差沿用99；该行QP次数/alpha描述99→100更新。MAXITER检查先于收敛检查，不能将更小的独立残差追认为 raw0。

本版本 `ocp_nlp_eval_residuals()` 仅汇总缓存，单独调用不能获得末态导数。新增 replay 使用同一生成库的独立 capsule：在原始结果落盘后，复制实际末态、请求参数和固定z0边界，调用固定版本已有的 alias/initialize/approximate_qp_matrices/approximate_qp_vectors_sqp 与 residual evaluation。**NLP/QP solve=0、iterate update=0**；求值前后 primal/dual 编码逐位不变，原 backend cache/raw 不被覆盖。诊断耗时与原请求计时分开。未捕获的iterate99 primal/dual仍标为不可用。

正常策略只执行原 warm→reset-cold，两次前缀 candidate 和目标初始化均与原 snapshot 逐位相同：

| 请求/attempt | raw | SQP / QP累计迭代 | 原缓存 res_stat | 实际末态 backend res_stat | backend秒 | attempt结束请求累计秒 |
| --- | --- | --- | --- | --- | --- | --- |
| cycle0 reset-cold | 0 | 81 / 489 | 6.472307384486342e-9 | 同缓存 | 0.124532685 | 0.124643606 |
| cycle1 warm | 0 | 80 / 562 | 9.038407106087831e-9 | 同缓存 | 0.138766869 | 0.138830409 |
| cycle2 warm | 2 | 100 / 701 | 3.604161053785693e-6 | 3.283900010905838e-6 | 0.172408357 | 0.172472189 |
| cycle2 reset-cold | 2 | 100 / 704 | 3.968920195468462e-6 | 3.616266605194207e-6 | 0.172697531 | 0.345307149 |

cycle0完整请求0.124683224 s，cycle1为0.138883168 s；cycle2两个attempt的backend合计0.345105888 s，**完整请求0.345332111 s**。cycle2仍为NOT_CONVERGED、candidate为空；两份实际末态 residual也都高于1e-7。时间没有超1 s，不代表收敛通过。

### B3. 完整 stationarity 最大分量与贡献

按实际 `[u4,z14]`/terminal `[z14]` 顺序重建374维完整梯度，包含20段动力学、memory、初始固定14维边界及其真实乘子、实际存在的path/terminal乘子。stage cost正确乘dt一次，不归一化或修补实际输出。原 `uh=1e12` 依据固定版本 `ACADOS_INFTY=1e10` 的mask处理可行性/互补项；stationarity不因margin为正就丢弃非零乘子。

四个被测末态的最大分量都为 **stage20 / physical velocity / `v_G_z`**，这里是NED质心速度分量，不是把deck-normal速度直接充当优化变量。

| 末态 | 带符号完整 r_stat 分量 | cost梯度 | dynamics贡献 | nonlinear constraint贡献 | bound贡献（本分量） |
| --- | --- | --- | --- | --- | --- |
| cycle0 | -6.472307360369072e-9 | +0.07342599568125602 | -0.07342599511000869 | -7.043554687588098e-9 | 0 |
| cycle1 | -9.038407085555984e-9 | +0.06972903233032250 | -0.06972904136871888 | -1.070699812871412e-14 | 0 |
| cycle2 warm | +3.283900010917434e-6 | +0.06639828608919918 | -0.06639500218917749 | -1.077144581834789e-14 | 0 |
| cycle2 cold | -3.616266605210435e-6 | +0.06639138890247645 | -0.06639500516907089 | -1.077151356382560e-14 | 0 |

完整向量与同iterate backend的最大绝对误差不超过 **2.994e-15**，通过事前冻结的逐分量 `5e-11+64 eps*max(1,sum(abs(contributions)))` 一致性门。初始bound贡献在stage0非零且已单独核对；上表terminal分量为0不代表省略初始条件。各stage及position/velocity/quaternion/memory/control分组最大值、全部带符号贡献见JSON。

reduced-objective gradient单列：cycle0=3.687666506579901e-7、cycle1=3.0133084444545e-10、cycle2 warm=1.094834826636084e-7、cold=1.205644393983702e-7。它不等于完整primal-dual stationarity；例如cycle0完整KKT通过，reduced gradient仍受非零约束乘子影响，不能用其替代验收。

### B4. 曲率归因：点态矩阵证据成立，完整迭代机制未观测

分别保存原缓存QP Hessian及其自身A/B、末态重新求值的GN QP Hessian、完整multiple-shooting exact Lagrangian Hessian、严格rollout reduced-objective exact Hessian。通过实际动力学Jacobian建立374×80切映射T，包含初始固定状态和a_next=u。LM按固定实现为各stage `dt*1e-6 I18`、terminal `1e-6 I14`，再计算 `T^T LM T`；不是80维 `1e-6 I`。AD的GN+LM逐项恢复同末态backend实际QP矩阵，通道矩阵之和恢复完整Hessian，均通过预注册矩阵门 `1e-9+2e-12*max(1,abs(reference_entry))`。

以cycle2 cold主导方向为例，归一化 `d^T T^T(GN+LM)T d=1`：

| 通道 | exact带符号曲率 | GN曲率 | exact-GN |
| --- | --- | --- | --- |
| terminal position/velocity | 0.377959466701 | 0.377959465117 | 1.584e-9 |
| terminal impulse J | 0.781538129971 | 0.576914601123 | **0.204623528848** |
| terminal energy E | 1.697119431e-6 | 1.011790322e-6 | 6.853291086e-7 |
| terminal separation v_sep | 1.569618869238 | 0.043993436423 | **1.525625432815** |

完整分解另包括stage position/velocity、attitude/rate、effort、slew、terminal attitude/rate；沿该方向实际dynamics乘子二阶贡献5.269005947e-6、约束乘子二阶贡献2.512306593e-14。LM的分母贡献1.061275307e-6；投影LM相对错误的80维LM*I最大元素差8.993437450e-7。**这一方向的主要GN遗漏曲率来自v_sep，其次J；不能把所有差异归因给energy或LM，也不能泛化成quaternion/dynamics在所有方向都无影响。**

| 实际末态 | max generalized eigenvalue，H_L/(GN+LM) | 最后alpha | 1-alpha*lambda，仅局部线性指标 |
| --- | --- | --- | --- |
| cycle0 | 2.586827849590 | 0.49 | -0.267545646299 |
| cycle1 | 2.661066422014 | 0.49 | -0.303922546787 |
| cycle2 warm | 2.730161021154 | 0.70 | -0.911112714808 |
| cycle2 cold | 2.730253856384 | 0.70 | -0.911177699469 |

cold严格rollout reduced exact/GN最大比2.730256754333，复现旧曲率线索；但reduced Hessian和实际带后端pi/lam的Lagrangian Hessian仍明确区分。末端normal velocity由cycle0的-9.04208e-5 m/s、cycle1的-8.73278e-5移至cycle2约-8.44743e-5；其量级接近冻结epsilon=1e-4。平滑separation残差二阶项在这一局部方向较显著，与GN遗漏项的通道分解一致。没有关闭成本或另求一个OCP。

**尚未观测**：逐次中间primal/dual、带符号误差交替序列和完整局部迭代映射。不能用residual norm比值或上面的负指标声称已观察到逐次交替，也不能证明原配置必然无法收敛。未发现这一固定末态梯度/导数计算的数值实现错误；这句话不掩盖下面另一个已证实的NH0覆盖缺口。

### B5. 新发现但未修复的初始约束接线缺口

第一次完整诊断在读取stage0 lam长度时停止，原预注册假设106维，实际为28；失败日志保留在`analysis.log`。随后检查canonical generator、固定template和生成header/C/JSON证实：**NH0=0，stage0只有固定z0上下界**。生成器未显式设置 `con_h_expr_0/lh_0/uh_0`；不能假定普通path会自动复制到初始节点。中间stage1–19有path39、terminal有42；candidate validator虽会复查stage0物理margin，不能替代backend约束绑定。

诊断已按实际布局修正并通过，而非杜撰缺失lambda。新增 `landing_initial_constraint_coverage_gate` 要求原path39在stage0正确接线，当前真实FAIL。原四份末态的stage0物理margins均严格为正，固定cycle2最小为0.127028642798；这仅说明被测末态未违反缺失项，**不足以证明该缺口是否影响求解过程或是否导致收敛阻塞**。

本轮未改backend约束集合、未补接NH0。该项是未完成的实现修复，不是诊断修复已完成后的自动PASS。下一轮需单独按原path39数学定义补接、记录lam布局变化、核对原请求/前缀和生成物；不能同时改变Hessian设置后把两种变化混作一个根因修复。

### B6. 本轮六场景、消融与执行边界

各正常reference仍3周期；actual final gap为最后实际C++ plant状态的support gap，预测终端另列在逐cycle日志。一个场景失败未阻断其他独立场景采集。

| Reference | 本轮结果 | 实际应用周期 | 执行秒 | actual final gap m | 最大完整请求秒 |
| --- | --- | --- | --- | --- | --- |
| SYN_STATIC | PASS | 3/3 | 0.15 | 0.02433213096396339 | 0.125554672 |
| SYN_TRANSLATION | PASS | 3/3 | 0.15 | 0.02433213096396825 | 0.141001595 |
| SYN_HEAVE | PASS | 3/3 | 0.15 | 0.02433190852784490 | 0.300506107 |
| SYN_ROLLPITCH | **FAIL** | 2/3 | 0.10 | 0.02540572855960815 | 0.343573801 |
| SYN_COMBINED | PASS | 3/3 | 0.15 | 0.02357458103915298 | 0.342994639 |
| SYN_INFEASIBLE | PASS：证书拒绝 | 0 | 0 | 0.03 | backend未调用 |

所有实际应用u0来自VALIDATED_CANDIDATE，独立C++ RK4核对state_after和最后实际状态通过；失败无应用命令、无plant推进。INFEASIBLE的零backend时间表示未调用，不是零耗时求解。以上四个成功动态/静态场景只属于0.15 s短时nominal offline验证，不是完整降落、接触或实时控制资格化。

A-CP：2周期有限成功；A-ATT：2周期有限成功；A-PRED：首请求NOT_CONVERGED、0控制。消融“有限或明确失败”契约通过，不等于A-PRED求解成功，不证明FULL更优。FULL/A-ATT、A-CP/A-PRED各数学通道仍由独立8项Python测试通过。

### B7. 本轮回归分层计数

| 测试 | 本轮实测 |
| --- | --- |
| 新RUN math/landing/scalar codegen与standalone构建 | PASS |
| generated C/C++ reference及导数 | 7/7 GTest PASS |
| solver/trajectory/snapshot/warm/reset/失败拒绝及新增诊断 | 15/15 GTest PASS |
| exact-request promotion | 0/1 GTest，**FAIL** |
| closed-loop harness | 3/4 GTest，**1 FAIL** |
| symbolic contract | 7/7 Python PASS |
| landing数学/消融通道 | 8/8 Python PASS |
| 完整stationarity/时刻/curvature/零次solve诊断 | 5/5 Python PASS |
| 初始path39绑定gate | 0/1 Python，**FAIL** |
| real acados scalar smoke | PASS，非landing资格化 |
| standalone CTest包装层 | **6/9 PASS，3 FAIL** |
| 本轮隔离colcon build | PASS；范围外既有unused-parameter warning保留 |
| 本轮包级安全C++ | **487/487 GTest，29/29 CTest PASS** |
| colcon test-result --verbose原始包装汇总 | 516 tests，0 errors/failures/skipped |

从本轮LastTest.log/XML独立计数：standalone为27个GTest（25PASS、2FAIL），另21个Python（20PASS、1FAIL）和1个非GTest scalar smoke目标；不把包装层重复计作独立用例。包级读取29份新GTest XML共487个case，CTests另29个，原始colcon516是487+29，不是沿用旧数值。29个安全目标对应30份已审计C++测试源；包含ContactRelativeState、TerminalNominalModel、两个Relative MPC测试及受影响安全契约，未执行会启动仿真/飞行的入口。

`analysis.log`的首次布局诊断失败与后续`analysis_layout_corrected.log`的5项通过同时保留。完整standalone exit=8必须保留；既有exact/reference失败未过滤或改EXPECT，新coverage失败也未标成expected-failure成功。包级PASS不能覆盖三项红灯。

### B8. protection、提交与下一任务

开始快照已与上一轮原始protection基线实际逐项比较：四项protected内容/mode/index/status、899个scope外文件与scope外index均一致。文档写入前audit确认本轮新增非ignored untracked为0、allowlist外新增为0、全部allowlist文件无尾随空白，Python AST和文档本地链接通过，两个git diff check退出码0。文档写入后的最终核验：保护比较无差异，收敛验收仍失败。`protection_comparison_documents_ready.json` 的session与historical比较均为changes={}，旧证据未变；`audit_documents_ready.json` 中两个git diff检查退出码均为0，语法、空白和文档链接检查无问题。最终证据索引另存evidence_summary.json。

本轮仅诊断修正和证据补齐通过，原固定请求收敛及NH0修复均未通过。因此不stage、不commit、不push，HEAD不变；旧staged HIGH_SPEED文件保持原index，不夹带提交。所有SITL/PX4/Gazebo、production controller/window/ownership修改、calibration/held-out、动态下降/contact **NOT_RUN**。

唯一下一任务：**初始节点path39绑定缺口的最小修复与独立同输入资格化**，不同时改变任何数值配置。随后是否进入GN/EXACT单因素资格化，取决于修复后原fixed request的实测；已拟定但未执行的具体方案见[implementation plan §15](../plans/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_PLAN.md)。这不是重复warm-start搜索，也不是重写NMPC或回到Q0。

```text
COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
TERMINAL_PX4_INTERFACE_NOT_QUALIFIED
DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED
U_terminal^qual = EMPTY
```

---

## 历史记录：2026-10-10 上一轮续接（不是本轮结果）

**`TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED`**。已真实复现、补齐诊断与回归并同步文档；**没有修复固定 ROLLPITCH 第三个请求的收敛阻塞，不能创建完成提交**。历史 readiness 和本包回归通过不能替代这两个失败的 promotion gate。

本次真实 checkout 为 `/home/j/ws_aruco_landing`，branch=`feature/predictive-landing-window`，HEAD=`938943a70b11ba569341f5809e6c9a7b82c88e7e`。沿用本任务原始 allowlist/protection baseline，没有新开 worktree、没有 reset、没有覆盖旧 RUN 或旧日志。

```text
BASE=build/terminal_nmpc_convergence_20261009_224234
RUN=$BASE/resume_20261010
主证据索引：$RUN/evidence_summary.json
真实重放：$RUN/replay/*.json
完整 standalone 输出：$RUN/standalone/Testing/Temporary/LastTest.log
CTest XML：$RUN/standalone_ctest.xml
包级 GTest XML：$RUN/colcon_build/aruco_precision_landing_cpp/test_results/
```

下文 A1–A7 是上一轮结果，仅保留追溯。其所有MAXITER的residual/res_stat均为backend缓存（iterate99），不是实际末态iterate100的独立求值；此前“最终残差”的表述已由本轮B2修正。后面2026-09-25记录亦属历史，不是本轮计数或当前下一任务。

### A1. 生成物、固定输入与不变性

当前源码已重新生成 math、真实 landing OCP 和 scalar smoke，并在全新 `$RUN/standalone` 构建。重放的 `dladdr` 实际路径为 `$RUN/generated/landing/libacados_ocp_solver_terminal_landing.so`；脚本核对 generator/config/manifest/shared library 的一致性 PASS，全部生成 C/header/JSON/shared-library hashes 已保存进主证据索引。

| 对象 | SHA256 |
| --- | --- |
| 原始 lossless request snapshot | `25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250` |
| frozen config | `13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466` |
| canonical landing generator | `a7ec8c88aae69384d3be0b35ce73e7bd8659b6efdc2e59d3f4fd70d196bf4917` |
| 本次 landing shared library | `38251b2de46e19a23817b1149707b6d8083cb3709aa4e4a2c698659f9816b288` |
| 本次 landing generated JSON | `1dbd5778c179a804ab344a0882602439571b6b88fdec1b541f5915d5cb0d9cbe` |
| 原始 allowlist 文件 | `b19439d0b3902aa60c3d8ccc3f2c5e982d4ef90016aeca7d389aa64afb1c1598` |

两次历史 VALIDATED prefix 的完整 candidate，以及 target warm 初始化，均与原 snapshot 逐位相同；snapshot 序列化往返保持原 bits/元数据，不重造场景输入。冻结 dimensions、RK4/quaternion/control-memory、全部 scenario 参数和3周期、成本/约束及 scale、CasADi3.6.7/acados固定 commit、SQP100/QP100/tol1e-8/LM1e-6 等均未修改。生成器的默认 FULL 尾参数 `[0,0]` 修正已经存在且通过当前通道测试；runtime 原本逐节点覆盖参数，不能将默认值修正视为收敛根因。

### A2. 精确请求对照与已经确认的失败通道

同一个 original target request，各诊断路径各调用 backend 一次，失败 iterate 仅进诊断。D 的两次前缀单独保存，绝非续算 target 失败解。CURRENT 是原有 normal policy，明确进行一次 warm 和一次 cold；没有第三次重试。

| 路径 | raw / SQP | res_stat | res_eq | res_ineq | res_comp | 请求累计秒 |
| --- | --- | --- | --- | --- | --- | --- |
| A：原合法 warm | 2 / 100 | 3.6041610537856927e-6 | 1.1102230246251565e-16 | 0 | 1.1205474808840869e-14 | 0.174498116 |
| B：同 capsule reset-cold | 2 / 100 | 3.9689201954684616e-6 | 2.2204460492503131e-16 | 0 | 1.120547004000424e-14 | 0.175494523 |
| C：fresh-cold | 2 / 100 | 3.9689201954684616e-6 | 2.2204460492503131e-16 | 0 | 1.120547004000424e-14 | 0.176098232 |
| D：fresh + 合法 shifted primal | 2 / 100 | 3.6041610537856927e-6 | 1.1102230246251565e-16 | 0 | 1.1205474808840869e-14 | 0.174566983 |
| CURRENT：warm→cold | 2 / 100，各 attempt | 与 A、B 分别相同 | 分别保存 | 分别保存 | 分别保存 | **0.347749171** |

A–D 均为 `NOT_CONVERGED`，public candidate 均为空。各路径 QP status=0、最后 QP iterations=7、有效 SQP 更新 alpha 最小为0.7；A/D 最终 cost=`0.10250100169921801`，B/C=`0.10250100169921875`。历史JSON保存逐SQP原始8列统计、初始化（含初始pi/lam）、runtime参数及原backend缓存残差；并未完整保存实际失败末态pi/lam。该历史证据缺口由本轮B2的新采集补齐，旧日志保持只读；不能继续把历史缓存称为末态残差。

**已经证实**：旧失败可逐位重现，当前主残差是 stationarity；本请求不是 equality/inequality/complementarity 超限、非有限输出或 QP failure。B/C 的初始化、统计、四种残差和 cost 逐位相同；A/D 的 primal 相同，最终数值结果相同，因此本请求未显示 reset/internal-memory 差异。当前已检数学通道及参考比较通过。

**尚未证实**：唯一可修复根因与能在冻结100次上限内通用收敛的初始化/稳定表达。上述结果不证明所有潜在数值机制都被排除，也不能归因成“acados bug”或问题本身不可行。

### A3. 本轮修复、失败实验与回归补充

本次完成的确定修复与补齐：

- 修复先前拒绝路径测试中 acados enum/int 混合列表的编译错误，改为显式 `std::array<int,4>`。保留首次失败构建日志；新增 plant assertion 中 optional state_after 的访问也已修正，并通过最终构建。
- 闭环测试对每个实际控制验证 candidate=u0、独立 C++ RK4 推进及最后一步 actual state；无控制时检查无 state_after/无候选。所有独立 reference 都继续执行，不因前一个失败跳过后续。
- 日志分离 actual final 与 predicted terminal、执行时长、每次 attempt 和累计时间，输出完整 SQP statistics。精确请求 promotion 与契约测试分成独立 CTest target，但默认均执行；promotion 没有被跳过或改成 expected-failure PASS。
- 当前已有 candidate-validator 污染测试、history/reset、snapshot roundtrip、FULL/A-ATT 数学通道均完成实际构建和运行。单元注入 raw/timeout 的证据与真实 landing run 明确分开。

预注册 I 仅把 z_N 的物理状态换为上一 VALIDATED 末端状态，其余 primal 不动、a_N仍为u19，fresh capsule 一次求解。结果 raw=2、100 SQP、res_stat=`1.48405128547191e-7`，backend=`0.172819908 s`，未通过，**未接入默认路径**。`$RUN/terminal_state_hold/` 保存初值、snapshot/library hash、terminal normal 与完整统计；初始 dynamics defect 没有单独汇总，不标成已测。上轮 H-WARM 已落盘结果也仍为 raw2、res_stat=`1.7200792928884212e-8`，不是本次新成功证据。E–I 所有失败实验都不构成可发布候选，不使用失败 history。

### A4. 六个固定 reference 的本次结果

以下 actual final gap 是最后一次**真实 C++ plant 推进后**的最小 support signed gap，不是优化预测末端 gap。failed solve 的未验证输出不计入已执行指标。

| Reference | 验收 | 实际应用周期 | 执行秒 | actual final gap m | 请求总耗时最大秒 |
| --- | --- | --- | --- | --- | --- |
| SYN_STATIC | PASS | 3/3 | 0.15 | 0.024332130963963389 | 0.125453596 |
| SYN_TRANSLATION | PASS | 3/3 | 0.15 | 0.024332130963968246 | 0.140879985 |
| SYN_HEAVE | PASS | 3/3 | 0.15 | 0.024331908527844899 | 0.299741822 |
| SYN_ROLLPITCH | **FAIL** | 2/3 | 0.10 | 0.025405728559608154 | 0.343295732 |
| SYN_COMBINED | PASS | 3/3 | 0.15 | 0.02357458103915298 | 0.340682290 |
| SYN_INFEASIBLE | PASS：证书拒绝 | 0 | 0 | 0.03 | backend 未调用 |

每个实际已应用控制均来自真实 acados 的 VALIDATED_CANDIDATE；ROLLPITCH 第三次失败未推进。CURRENT standalone replay 与 reference 属于不同执行，耗时分别报告，不混用；所有 timing 仅是本机 offline development evidence。

A-CP：2周期成功；A-ATT：2周期成功；A-PRED：首请求 `NOT_CONVERGED`、0控制、candidate为空。三者“有限或显式失败”契约 PASS，FULL/A-ATT 正反数学通道和 A-CP/A-PRED 预期通道隔离另由 landing tests 验证，不能由总 cost 单独推断，更没有 FULL 一定更优的结论。

### A5. 本次 targeted / affected regression

| 测试层 | 当前结果 | 证据 |
| --- | --- | --- |
| generated C 对 C++/合法样本导数 | 7/7 GTest PASS | standalone LastTest.log |
| frozen symbolic contract | 7/7 Python PASS | 同上 |
| real acados scalar smoke | PASS，仅工具链 | 同上 |
| solver/trajectory/snapshot/reset/拒绝契约 | 14/14 GTest PASS | 同上 |
| fixed cycle-2 promotion | **0/1 GTest，FAIL** | 同上及 replay JSON |
| landing/formulation/ablation 通道 | 8/8 Python PASS | 同上 |
| nominal closed-loop harness | **3/4 GTest，1 FAIL** | 同上 |
| standalone 总 CTest | **5/7 PASS、2 FAIL** | standalone_ctest.xml |
| affected package 新隔离构建 | PASS | `$BASE/resume_20261010_colcon_build.log` |
| affected package 安全 C++ 回归 | **487/487 GTest，29/29 CTest PASS** | `$RUN/colcon_build/.../test_results/` |
| colcon 原始包装汇总 | 516 tests，0 errors/failures/skipped | `$BASE/resume_20261010_colcon_test_result.log` |

独立 harness 的 GTest 合计为26个（24 PASS、2 FAIL），另外15个 Python tests及1个非GTest smoke目标；不得把 CTest wrapper 再计作独立用例。包级487+29对应原始colcon516，不是复用历史“516”。包级测试清单由 CMake 登记并检查30份测试源文件，29个目标均不启动仿真/飞行节点；`time_source_guard_test` 仅使用 rclcpp::Time。

ContactRelativeState、TerminalNominalModel、relative_mpc_controller_test、relative_velocity_mpc_controller_test、ownership 等全部包含在本次29目标中。SITL/PX4/Gazebo、生产节点、uncertainty/held-out capture、物理下降/contact、全包 Python experiment tests **NOT_RUN**，不得外推。

### A6. 保护、提交与边界

开始与本次文档写入后的逐项 protection 比较均 **PASS**：四项 protected 内容/hash/mode/index/status、899个 scope 外文件及 scope 外 index 与原始 baseline 一致，changes={}；没有重设 baseline或扩展 allowlist。证据为 `$BASE/protection_comparison_resume_20261010_before.json` 和 `$BASE/protection_comparison_resume_20261010_documents_ready.json`。`git diff --check` 与 `git diff --cached --check` 实际 exit=0，日志为 `$BASE/resume_20261010_diff_check.log` / `$BASE/resume_20261010_cached_diff_check.log`。

新增 untracked 另行检查：16个交付文件全部属于原24项allowlist，范围外新增为0；两项历史 protected untracked 保持原状态，没有暂存。新文件无 trailing whitespace/缺失末尾换行，Python AST 与各受影响文档本地链接检查 PASS，证据 `$RUN/scoped_file_checks.json`。

收敛 promotion 仍 FAIL，因此没有 stage/commit/push；HEAD 保持前述值。历史 HIGH_SPEED 文件仍 staged，不随本任务提交。生成物、依赖、日志、snapshot 和实验脚本都位于 ignored build RUN，没有提交。

```text
COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
TERMINAL_PX4_INTERFACE_NOT_QUALIFIED
DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED
U_terminal^qual = EMPTY
```

### A7. 唯一下一任务

**在原 frozen OCP/backend/门限不变下修复 `SYN_ROLLPITCH cycle_index=2` stationarity 收敛，随后重新通过现有 Terminal NMPC nominal offline closed-loop 全部必要门。** 使用现有精确请求和逐 attempt 证据形成新的单因素假设，不重复失败初值、不从失败解续算、不重新实现整个 NMPC、不退回 Q0。

仍未获得“known-trajectory SITL safe-altitude Terminal NMPC shadow/rehearsal 独立资格化方案”的阶段转移条件，本轮结束即停止，不自动执行它。完整命令见 [offline build guide](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

---

## 历史记录：2026-09-25（以下保持原始表述，仅作旧证据）

日期：2026-09-25

## 1. 最终判定

```text
TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_BLOCKED
```

本轮已完成真实 ROS-free contact-point impact-aware Terminal NMPC 的代码实现、真实 acados landing OCP codegen、严格 synthetic trajectory/input/candidate/failure contract、cold/warm lifecycle、deterministic nominal offline receding-horizon runner 与 targeted/regression tests。

但必要 reference gate **SYN_ROLLPITCH 未通过**，因此本轮不得写 READY，也不得创建 `feat(nmpc): validate synthetic terminal closed loop` 提交，更不得自动进入 SITL/PX4/Gazebo。

该结果仅属于 nominal/offline development evidence。以下状态保持不变：

```text
COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
TERMINAL_PX4_INTERFACE_NOT_QUALIFIED
DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED
U_terminal^qual = EMPTY
```

## 2. Real landing OCP / backend

状态：**PASS**

canonical generator：

```text
scripts/generate_terminal_landing_ocp.py
```

`scripts/generate_terminal_nmpc_ocp.py` 仅保留为兼容 launcher，调用同一个 canonical generator，不维护第二套 symbolic formulation。

冻结布局：

```text
physical x = 10D
augmented z = 14D = x10 + control-memory a4
u = 4D
runtime p = 54D = deck19 + physical33 + variant2
N = 20
dt = 0.05 s
H = 1.0 s
stage residual = 20D
terminal residual = 15D
path margins = 39D
terminal margins = 42D
```

backend：

```text
CasADi 3.6.7
acados v0.4.0
commit 43354449192aa51557abda37d1bc17d907077354
DISCRETE
SQP
GAUSS_NEWTON
PARTIAL_CONDENSING_HPIPM
MERIT_BACKTRACKING
max_iter = 100
QP max_iter = 100
tol = 1e-8
LM = 1e-6
cond_N = 5
ric_alg = 0
```

本轮生成物位于 ignored RUN：

```text
build/terminal_nmpc_closed_loop_20260924/
```

历史 readiness evidence 未覆盖。

## 3. A-ATT semantic correction

状态：**PASS（实现语义修正）**

断点恢复后审计发现，早期草稿中 variant 参数方向存在错误：C++ 传入的是 `no_terminal_attitude=1`，但 generator 曾把第二个 variant 参数按 `attitude_enabled` 使用，导致 A-ATT 实际没有按冻结定义关闭 terminal attitude/rate channel。

现已修正为：

```text
full:
  stage attitude/rate objective = enabled
  terminal attitude/rate objective = enabled
  terminal attitude/rate constraints = enabled

A-ATT:
  stage attitude/rate objective = unchanged
  terminal attitude/rate objective = disabled
  terminal attitude/rate constraints = disabled
```

没有修改 reference scenario、权重、安全约束、KKT tolerance、100-iteration gate 或 backend 配置来制造 PASS。

## 4. Solver / trajectory contract

状态：**PASS**

`TerminalSolveRequest` 包含：

- x0
- previous_control
- TerminalNominalParameters
- SyntheticDeckTrajectory
- variant
- expected epoch
- request sequence
- request time

`TerminalSolveResult` 区分：

```text
INVALID_INPUT
NOT_CONVERGED
SOLVER_FAILURE
INFEASIBLE_WITH_CERTIFICATE
TIMEOUT
REJECTED_CANDIDATE
VALIDATED_CANDIDATE
```

仅 `VALIDATED_CANDIDATE` 可以暴露 candidate。失败不返回 zero thrust、hover command、previous u0 或 hold-last command。

`SyntheticDeckTrajectory` 支持：

```text
STATIC
CONSTANT_TRANSLATION
HEAVE
ROLL_PITCH
COMBINED
```

每次严格生成 21 个 exact nodes，`dt=0.05 s`、`H=1.0 s`，roll/pitch attitude 与 `omega_D^D` 来自同一个解析运动及解析导数；无 interpolation、SLERP、hold-last、Gazebo GT、rosbag 或 production estimator。

## 5. Input / candidate validation

状态：**PASS**

pre-solver fail-closed 覆盖 nonfinite state/control、非单位 quaternion、非法 physical parameters/evidence、wrong node count/grid/horizon、wrong/zero epoch、missing provenance、wrong prediction contract、future/stale source、invalid deck node、request/evaluation time mismatch 与 initial fixed hard-path violation。

candidate validation 保持：

```text
raw acados status = 0
solution finite
KKT max <= 1e-7
max discrete dynamics defect <= 1e-8
minimum scaled path margin >= -1e-8
minimum scaled terminal margin >= -1e-8
quaternion norm error <= 1e-8
SO(3)/state domain valid
elapsed <= 1.0 s
raw signed support gap never clipped
```

## 6. Cold / warm / failure semantics

状态：**PASS**

- first solve cold；
- previous result 只有 VALIDATED_CANDIDATE 才能形成 warm history；
- same config/model/grid/epoch + adjacent request 才接受 warm start；
- warm 使用 shifted controls、新 z0，并从新 z0 重新 roll nominal dynamics；
- warm backend non-success 时清 backend state，并对同一 request 做 cold retry；
- raw nonzero status 不自动解释成 infeasible；
- independent horizontal reachability certificate 才允许 `INFEASIBLE_WITH_CERTIFICATE`；
- failure candidate 恒为空。

solver targeted test 在最终 A-ATT 语义修正后仍 PASS。

## 7. Reference scenarios

状态：**FAIL（SYN_ROLLPITCH）**

最终 formulation 与固定 scenario 下：

| Scenario | result | completed cycles | 说明 |
| --- | --- | ---: | --- |
| SYN_STATIC | PASS | 3/3 | all cycles VALIDATED_CANDIDATE |
| SYN_TRANSLATION | PASS | 3/3 | all cycles VALIDATED_CANDIDATE |
| SYN_HEAVE | PASS | 3/3 | all cycles VALIDATED_CANDIDATE |
| SYN_ROLLPITCH | **FAIL** | **2/3** | cycle 2 raw=ACADOS_MAXITER |
| SYN_COMBINED | PASS | 3/3 | all cycles VALIDATED_CANDIDATE |
| SYN_INFEASIBLE | PASS | 0 | independent certificate, backend not called |

### SYN_ROLLPITCH failure evidence

cycle 0：

```text
semantic = VALIDATED_CANDIDATE
raw = 0
SQP iterations = 81
KKT max = 6.47231e-09
max dynamics defect = 1.11022e-16
min path margin = 0.015113
min terminal margin = 0.0135928
```

cycle 1：

```text
semantic = VALIDATED_CANDIDATE
raw = 0
SQP iterations = 80
KKT max = 9.03841e-09
max dynamics defect = 1.11022e-16
min path margin = 0.0130176
min terminal margin = 0.0116419
warm accepted = true
```

cycle 2：

```text
warm attempt raw = ACADOS_MAXITER
cold retry raw = ACADOS_MAXITER
SQP iterations = 100
KKT max = 3.96892e-06
semantic = NOT_CONVERGED
candidate = none
```

这说明 blocker 不是“raw status 被错误解释为 infeasible”，也不是单一 warm lifecycle failure；warm attempt 与按 contract cold retry 都在固定 100 次 SQP 后未达到冻结 KKT gate。

本轮尝试过一个仅改变 cold initial guess 的解析 deck-rate 实验；该实验会引入 HEAVE QP failure，因此已完整撤回，不进入最终实现。没有据此修改 formulation/scenario/safety gate。

## 8. Ablation sanity

状态：**PASS（sanity only）**

- A-CP：finite VALIDATED_CANDIDATE，intended channel 与 full 有数值差异。
- A-PRED：明确失败（当前 run 为 NOT_CONVERGED），candidate 为空；没有调参制造 PASS。
- A-ATT：修正语义后 2-cycle finite VALIDATED_CANDIDATE。
- 不宣称 P-FULL 必须优于任一 ablation。

## 9. Targeted / toolchain tests

最终 standalone CTest：

```text
generated_model_test           PASS
symbolic_contract_py           PASS
nonlinear_ocp_smoke            PASS
terminal_nmpc_solver_test      PASS
terminal_nmpc_closed_loop_test FAIL (SYN_ROLLPITCH)

4/5 CTest PASS
```

旧 readiness toolchain regression 在本轮已重新验证：

```text
generated_model_test   PASS
symbolic_contract_py   PASS
nonlinear_ocp_smoke    PASS

3/3 PASS
```

scalar nonlinear OCP 仍只作为 toolchain regression，不作为 landing solver。

## 10. Frozen baseline / affected package regression

在本轮实现阶段已实际运行：

```text
contact_relative_state_test            PASS
terminal_nominal_model_test            PASS
relative_mpc_controller_test           PASS
relative_velocity_mpc_controller_test  PASS
```

安全 `_test$` 集合：

```text
29/29 CTest PASS
```

colcon：

```text
1 package finished
516 tests
0 errors
0 failures
0 skipped
```

本轮未调整 BL0/BL1/BL2。

## 11. Scope / protection

未启动或执行：

- PX4 SITL
- Gazebo
- flight node
- production Terminal NMPC
- body-rate/thrust publish
- real handover
- dynamic descent/contact
- production landing window
- prediction uncertainty calibration / held-out capture
- high-speed 2/4/6 benchmark

四项历史 dirty/index state必须继续原样保护：

```text
A  docs/plans/HIGH_SPEED_CONSTANT_VELOCITY_RELATIVE_MPC_BENCHMARK_PLAN.md
 M scripts/plot_typical_moving_deck_landing_trajectory.py
?? docs/plans/FINAL_THESIS_RESEARCH_TARGET.md
?? docs/reference/PROCHAZKA_2024_MPC_FAA_BENCHMARK.md
```

## 12. Commit gate

状态：**FAIL**

必要 closed-loop gate 未全通过，因此：

```text
NO COMMIT
NO PUSH
NO SITL PROMOTION
```

不得创建：

```text
feat(nmpc): validate synthetic terminal closed loop
```

## 13. 下一任务

当前不能推进到 known-trajectory SITL safe-altitude shadow/rehearsal。

下一项仍属于本轮 A-route 收口：

> 在不改变冻结 formulation、安全门、reference scenario、100-SQP 上限与 KKT gate 的前提下，定位并解决 SYN_ROLLPITCH 第 3 个 receding-horizon request 的 acados 数值收敛 blocker；完成后重新运行全部 targeted / reference / regression / protection gates。

只有 SYN_ROLLPITCH 必要 gate 与其余 gate 全部真实 PASS 后，才允许把 readiness 改为 `TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_READY`，并把下一任务切换到 SITL safe-altitude shadow/rehearsal。
