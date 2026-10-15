# 预测校准数据分离守门验证

2026-10-11，状态 **PREDICTION_DATASET_SEPARATION_GUARD_VERIFIED**。实际仓库RUN=`build/prediction_dataset_separation_20261011`。本轮只实现和验证评分前metadata/原始字节SHA分离，不执行新真实校准，不读取真实Bag、保留heldout或启动ROS/PX4/SITL；真实joint/execution registry EMPTY/H0、旧10/10 NOT_CALIBRATED保持。恢复20ms空窗是否允许独立执行模型重放故障前已采用命令的语义澄清仍待答复，本轮未据此推进任何plant。GOAL未完成。

已有工具仅凭seed namespace区分development/design/heldout，episode/dataset SHA包括可修改的manifest和名称，不能发现复制同Bag后改名。本轮在现有evaluator增加validate_dataset_registry，复用原seed验证；formal design/heldout必须显式--dataset-registry，完整登记identity/文件SHA/schema/role/usage/source哈希及selected/原design dataset一致后才允许评分。同db3 SHA在任何两episode复用均拒绝，重复episode/错误namespace/已登记使用/缺角色/未知schema/hash损坏拒绝；同metadata但不同raw data不拒绝。评分中源字节变化再次哈希拒绝，不生成bound/coverage/calibration。

设计artifact追加schema v2、完整design_dataset及本次registry SHA；heldout确认artifact自身SHA和原设计数据身份。旧v1 artifact保留，只因缺分离证据拒绝进入新formal入口，未修改旧报告或以新门重评旧数据。development无registry旧诊断入口保留。成功结果保存dataset_use_receipt并声明registry使用状态必须由外部更新；不擅自写外部registry，不证明跨运行持久one-shot。43个既有函数/类、原量/coverage/seed/quantile/conformal/trusted-H常量与算法保持；calibrate_design只增加traceability元数据，main只增加数据守门/receipt。包CMake仅添加9行新Python测试登记，保留原dirty内容，无新依赖或production订阅/控制改动。

## 实际测试

- 首次新增14/14与原校准10/10通过，初始实现/日志保留。补source-scoring期间变更拒绝、格式/unique检查后15/15新测试通过；随后删除本次新增的重复selected唯一性检查，仍由共享checked_dataset处理，不改变用例或门；最终两CTest和独立测试实际重跑见命令结果。
- CMake实际新prediction_dataset_separation_tests与原prediction_uncertainty_calibration_tests：2/2 PASS，含15+10单测。新CLI/mocked residual评分路径核对设计metadata/使用receipt和heldout原设计身份；模拟样本中的CALIBRATED/H=.1仅为mocked数学路径结果，临时fixture销毁，没有真实预测资格或安全概率结论。
- 保存SYNTHETIC_METADATA_ONLY下三份假opaque payload、metadata/registry/污染registry/scope，实际CLI缺registry退出2、db3跨角色复用退出1。两个rejected输出目录均不存在，未执行dummy replay、未加载ROS Bag或评分。非零是预登记拒绝用例，不改成PASS退出码。
- 已登记source在mock-score期间改变时RuntimeError、已建独占output仍为空，calibration/coverage/receipt均不写；mock断言所有前置失败0 score、0 output。未知角色/非法seed、同split复制、registry/dataset/artifact篡改、已用formal记录和design证据不匹配均实际拒绝。
- AGENTS source ROS/消息workspace、--symlink-install/compile_commands新隔离build成功；33审计pure C++ targets：571 GTest，colcon raw604、0 error/failure/skipped。两metadata入口另报，不重复累计独立数据样本。仅原unused geometry_proximity_candidate warning保留。新包回归不启动launch、在线节点、控制或SITL。

## 证据、限制与后续

前置理论/构建及precode_contract、改前evaluator/CMake源保存。run.py独占记录每个argv/env/退出码/elapsed/log，metadata_ctest XML、新旧单测和实际拒绝CLI日志、source/compiled dependencies/AST invariance/artifact SHA及15历史树保护见actual_facts、verification、protection_comparison。当前数学门保持；上一轮cold→fresh 1e-9 FAIL、原native double 5e-5 FAIL与50ms miss只读，未stage/commit/push/reset/clean。

SHA检验能发现字节复制及可见登记冲突；重新编码/裁剪后产生新SHA、共同采集来源未声明、人工虚报UNUSED不能由该门证明独立。本轮没有建立真实数据来源/使用登记，尚缺新的独立calibration/test数据、来源与完整轨迹联合coverage、执行残差和真实H。registry外部更新/one-shot生命周期仍需独立审计。默认GN/guard OFF/三冻结基线和运行禁令不变。继续推进共同任务公平比较/消融与连续恢复；空窗重放依赖待确认语义，触地/反弹/settle、真实PX4采用/50ms/WCET及最终GOAL均未完成。[[GOAL:CONTINUE]]。
