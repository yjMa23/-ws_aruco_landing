# 第262帧见证残差局部修复与验证

## 范围与当前结论

2026-11-06用户明确批准局部复现、必要最小修复及针对性验证。从UTC10:01:18.568117至13:01:18.568117，最多3小时；原run root持久12GiB、scratch2GiB及磁盘余量2GiB保持。本轮不启动第6次完整STATIC、actual-strict、SITL/Gazebo或硬件，不改第5次FAIL。

单见证反例已精确复现并修复：保留原约束和1e-9门，原U−L从1.5714773171984775e-9降为4.799786817999419e-10。完整原P和上下界证书经过独立精确有理数核验。真实Source前缀0—262同序重放及完整独立数学核验均已通过：263观测/96发布，原观测全部一致，第262帧无失败。独立回执VERIFIED_DYNAMIC_SOURCE，verified/validated/deterministic_source_verified均true；仅限保存输入的Source数学资格。

## 原因与最小生产修改

固定第5次axis2/group3/model93（global leaf91、owner3/local30、revision79），方向sign+1、未来时间0.16，P为424原行加14单位盒行。原raw来自1次换基的numeric optimum，未调用HPIPM或provider，不属于第148帧中点退化问题。原center与同帧group1的HPIPM严格点一致。

决定原MIX比例的是row406。raw精确违约4.760201396055903e-18，但原区间上界为2.0816681711721688e-17；center余量下界仅1.3206623294959028e-12。该保守量使tau=1.576205600258499e-5；收缩目标损失解释原gap约99.99324%。原见证可行，问题在于过度保守，未降低严格证书要求。

生产修改仅在witness.cpp内部逐行残差函数：保留原区间，再计算从-b起逐项显式FMA的向外区间，取两者交集；新分支非有限时返回原区间，原分支异常仍失败。strict_point入池、numeric门、原tau公式、目标区间、单位盒、期限、HPIPM、控制器均不变。理论与构建见[残差区间认证](../reference/WITNESS_RESIDUAL_CERTIFICATION.md)。

| 固定单见证 | 原实现 | 修复后 |
| --- | ---: | ---: |
| tau | 1.576205600258499e-5 | 4.8134885325543476e-6 |
| 固定U | 0.006652371183823721 | 0.006652371183823721 |
| L | 0.006652369612346404 | 0.006652370703845039 |
| U−L | 1.5714773171984775e-9 | 4.799786817999419e-10 |
| 精确MIX最小余量 | 1.605646816220189e-17 | 1.5968880717276168e-18 |
| 原1e-9门 | FAIL | PASS |

## 已完成验证

- RED：冻结原实现单见证逐值复现CPJ的tau、点区间、U/L/gap；真实完整P回归在原实现失败，27项中26通过、此项失败，原日志保留。
- GREEN：square-root入口3个CTest通过，包含27项主GTest、4项残差边界GTest和1项独立Python证书核验。固定夹具SHA并实际调用WitnessBank，Fraction检查全部438行、原raw/center身份、精确MIX、目标下界及固定六行非负上界证书。
- 额外独立边界核验：10个有限算例、70行精确外包、2种非有限回退及3种原失败保留通过；原/新实现均拒绝错误舍入、FTZ、DAZ。原完整P的raw和center新区间均包含精确残差且不宽于旧区间，14盒行保持。
- 原合成独立数学核验通过8请求、22支持、6见证算例和4线性步；仅合成资格。
- 共享调用者fresh构建与测试通过：current_witness 22个CTest；joint_dual_lift 1个CTest/22项GTest；row_cone_live 2个CTest/28项GTest。上述含共享回归；连同square-root实际共296次GTest执行，按完整测试名去重263项，另1项Python精确测试，不将重复执行充当新增覆盖。
- 按AGENTS执行三包工作区构建、测试及逐包结果检查：aruco_detector 47、aruco_precision_landing_cpp 711、moving_deck_sim 33，共791项，0错误、0失败、0跳过。
- 独立代码/数学复审scope-limited PASS。审查发现最初将新夹具测试放入共享primitive_test.cpp会破坏另一个构建入口；已移至独立witness_endpoint_test.cpp，primitive_test.cpp恢复原样，受影响入口重新构建通过。原失败日志保留。

## 实际Source调用链验证

本轮隔离重建真实Source closure，包含修复后的demand_backend，再链接Source-only重放程序。输入只使用diagnostic_5保存的0—262观测对应机体位置/速度，逐条比对重新生成观测；不推进plant/NMPC。外层监督原run root容量及绝对截止，提前5分钟保留封口时间，失败即停。独立reader实际重建263观测、96发布、26400个当前P、10227310条物理行、246580份支持证书、105600份全局端点证书和19200个连续cell，全部通过。

producer已自然exit0，67.93秒，263请求、96发布、观测逐条一致，无失败帧。新Source-only ELF SHA256为895aaf5b2c0dd230e0ffdc817e2cfa58b30d8c211967979b458892338ff0b653；实际链接的libdemand_backend.a为2c1b580d05aace349a51f76d0c0c9a8b49cb6ba90d6dcdd543be89be88e49b92。独立reader于UTC10:33:59.710517开始，UTC11:29:17.872674自然exit0，耗时3318.1621545748785秒，无停止原因；后置身份检查通过，UTC11:29:20.984644封口PASS_TARGETED_SOURCE_PREFIX_MATH_ONLY。新证据和原输入在核验期间保持，原账本SHA保持。

第262帧六轴24组的最大生产gap为4.799786817999419e-10，仍位于原失败axis2/group3。13项binary64来源检查确认model93、完整P、query、raw、center、上界权重和sparse_bound与原保存值相同，center仍来自group1/leaf91的backend.primal；见evidence/reviewer_repro/source_endpoint_comparison.json。独立构建审查核1476个成员并从ELF确认FMA调用，证明补丁实际进入Source调用链。

最终回执SHA256为4cb966c55c16792735d2eb57cbb16e0c4e5fa6c58ef471c65671738c1e3769fb；source_prefix/result.json为e370a550b7c2e910a805cdf87f8586b0cedbabfbc594638f27f11fcab451d42c。封口总run root为11588372125B（含31B scratch，约10.79GiB）<12GiB，可用磁盘6968152064B>2GiB；本轮至数学封口约88分钟，未触及3小时截止。

## 证据入口与身份

全部新构建、日志与原始证据位于：
`build/contact_observed_static_20261028/witness_repair_20261106/`。

- `preflight.json`：原授权起止、容量、HEAD及账本身份。
- `evidence/red_test.log`、`evidence/certificate_checks.json`及`certificate_tests.log`：真实RED/GREEN。
- `evidence/reviewer_repro/refinement_verification.json`：旧/新见证、完整P和边界独立核验。
- `evidence/synthetic_verification.json`、`related_checks.json`、`workspace_checks.json`：相关验证。
- `evidence/review_code/`：独立审查及构建阻断修复复核。
- `source_prefix/prepared.json`：新ELF、真实链接库、源码及旧输入身份。
- `source_prefix/source_replay_process.json`、`source_reader_process.json`、`result.json`：实际Source与独立reader均自然exit0及后置身份核验PASS。

固定回归夹具SHA256为9f04c090cf2d9233c22656628c4d342de2a5ee921191fa3cd5b6a37d87522dc1；原frame262/input.json为7e7d1752ae811fca1b878508837e402476506ae0c7bbfbaffaa996f8b1abc345，axis_2.cpj为61d49f9a21860cafddbca821cb2490ba701f1485760d39e245ee0b4e3eeb0f11。

独立调用现有full.case_identity仅重建身份：原case仍2547个成员、2354467492B，摘要21ed99048ed6077b89fb88a20135d372c8c4f7ae2223b46f30a896a670647790；原终审7个封口成员和旧ELF SHA均保持。详见evidence/reviewer_repro/final_original_case_test_audit.json。

原完整账本仍5条，当前SHA256为7b11739cd4e0582259cb3e4533c87dd44d194ec7bca536a1075d1ddeffd04802。本轮授权修改了当前witness源码，不能宣称旧全源码冻结仍相同；旧失败case、旧ELF和账本独立保留且已核身份。

## 适用限制

本轮局部数学通过不等于完整降落。第5次功能FAIL、actual-strict NOT_RUN、source_gate/qualified/full_offline_goal_pass仍false；第6次完整任务未启动。旧视频仅为原13.1秒失败前缀回放，停止时足端离板约3.66m，未触板。后续工作仅见[NEXT](../plans/NEXT_DEVELOPMENT_PLAN.md)顶部，不将局部修复或保存轨迹重放冒充新的闭环任务。
