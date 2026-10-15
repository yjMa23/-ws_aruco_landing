# 冻结源码基线离线桥接：完整执行参考通过，冷实例门保留失败

2026-10-11，状态 **FROZEN_BASELINE_SOURCE_WIRING_VERIFIED_WITH_COLD_GATE_RETAINED_FAIL**。实现与证据在实际仓库，RUN=`build/contact_baseline_bridge_20261011`；整体acceptance=false，GOAL未完成。仅ROS-free显式known-synthetic development，runtime/formal=false、真实联合资格EMPTY/H=0。全部运行禁令、冻结算法/参数/输入/阈值保持，未stage/commit/push。

## 实现范围与参数

新增test/contact_baseline_offline六个文件，复用原MovingTargetTrackingController、MotionPredictor、PredictionInformedReference、RelativeMpcController和已存在原生PX4适配，不复制控制算法，不接production node/CMake。三个source profile使用当前YAML的42相关字段与原combined_s1 manifest中PIRMPC vff=.25；Rule/Relative vff=1、adaptive=true/gain上限1.2、MPC N20/model dt=.05及全部原权重/限幅/strict solved/tol/20ms保持。生成器保存来源SHA及所有有效字段；未读取Bag或held-out评分。这是当前冻结源码配置加历史覆盖，**不是历史完整运行参数快照或已辨识执行域**。

桥接保留当前QP的deck-minus-body p/v，PIRMPC仅改变位置参考，future twist不使用；prediction异常走原CV参考。原primary/parallel rule每周期同步计算，terminal不solve、清QP warm与previous control，选当次有效rule；原strict失败同样回退并分别记录。parallel rule无效时保留当次有效primary，不伪造rule。新增无效bridge-domain输入无output、清history、消费方0 advance。原hold-last、垂直下降/视觉/GNSS/触地任务未移植，legacy有效rule fallback不改变终端NMPC失败0 command/0 advance合同。

coordinate_transform集中新增同采样时刻固定FRD杆臂p/v/a转换，保留R(omega×r)、R(alpha×r)及向心项，finite/单位q/overflow拒绝，不自动修复非法q。原有接口未重写，新增6用例；coordinate完整18/18，其余五个原math入口全部通过，六入口合计106 GTest。三份改前core源已保存，原case保留。

## 实际测试与完整执行

| 入口 | 实际结果 |
| --- | --- |
| standalone_initial configure/build | exit0；新bridge6/7，初次错误dt预期FAIL，suite exit8 |
| standalone_final configure/build | exit0；新bridge7/8，真实reset后与新实例一致性FAIL |
| 六个math入口 | 全部PASS，106 GTest |
| 原native GTest / float独立参考 | 9/9 PASS、334条PASS/max2.384185791e-7 |
| 原native double独立参考 | 23条rate FAIL/max2.314115334e-4，原5e-5门不变 |
| standalone_final完整CTest | 8/11通过、2 FAIL、1依赖Not Run、exit8 |
| 独立直接验算完整bridge_cases | exit0、600 point/native记录与6000 plant步PASS |
| 原window / NMPC / 预检 | 12/12（200 GTest）、22/22、6/6 PASS |
| 原ROLLPITCH / 冻结HEAVE | qualified replay exit0，输入SHA不变 |
| AGENTS隔离symlink包级 | 571 GTest/33 CTest targets；raw604，0 error/failure/skipped |

15个完整2s episode=三source profile×五原synthetic scene运动参数；各40次native实际反馈/400个.005s RK4步，合计600/6000。统一COM(.04,-.025,-.5)、roll.005/pitch-.007和previous hover14.715；实际B输入由COM沿-r_BG转换，synthetic r_BG=[.02,-.01,.03]。左极限held omega、alpha=0用于ZOH反馈，未建模rate切换的impulsive alpha，不宣称真实定位/导数标定。body Z=current deck Z-.6、vertical FF=current deck Vz、yaw0；20 tracking/10 explicit terminal/10 tracking是适配phase schedule，**不是窗口/下降/触地任务**。physical29.43 N、m1.5/g9.81/native默认参数是既有synthetic假设，旧task30不改。actual q永远来自plant，不用desired覆盖。

180个same-input手工原classes接线周期匹配DTO/current QP/first-u；future position只改位置参考、future twist忽略、三种bad prediction回退、27无效输入拒绝/0 advance均通过。完整执行控制、COM/B点反馈、phase/solver/warm、原39 path/42 terminal余量和耗时均保存CSV；独立Python只从输入及自身运算重算native float与RK4，不以actual内部输出为expected输入。

600 point复算max1.110223025e-16（预算1e-12）、native float max1.490116119e-8（原5e-5）、6000步plant max2.498001805e-16（原1e-10）。C++独立long-double ZOH max5.204170428e-16、全6000步39/42连续plant与nominal评价逐项同预算一致。sampled path违规0，最小原margin .254304716984；6000个sample均有terminal负余量，最小−36.4075566645，保留而不裁剪。成功率、实际触地p/v/R/omega、contact冲击/反弹/settle未测量=null，不能据15段完整tracking推断公平着陆排序。

complete bridge+native 600次P95=.185768ms、P99=.314716ms、max3.182402ms，50ms miss0；含MPC的300次bridge P95=.257654ms、max3.176962ms。它是legacy bridge时耗，不是NMPC完整调用或WCET。并行回归时原多机会window完整API153次P95=32.698ms、P99=47.302ms、max53.651ms、50ms miss2；solve144次max48.722ms。旧102.090ms/6次、52.576ms/1次、56.582ms失败保持；仍只通过原1s开发门，不宣称50ms实时资格。

## 两项保留失败及独立审计

首次新增测试把dt=.025误认为原MPC非法；源码input_is_valid只要求dt正，离散model仍用配置.05。改前source、suite/XML/cases/log保留；dt_oracle_correction_contract在改前登记同输入直接原类审计。audit_run exit0：warm dt .025与.05首命令相同，新独立current speed10请求primal infeasible。原.025输入仍在更正用例中，验证strict success/warm持续，另增加真实speed10失败用例；未替换任何原冻结失败输入或阈值。

新失败用例的rule fallback、strict失败和下一次warm=false均通过，但reset后首命令对全新实例的1e-9门失败：两模式误差1.0291643430178838e-6。**该断言/输入/门保留失败**，cold_gate_failed_test_source、suite_final均保存。reset_audit_contract登记后，直接构造原classes，实跑相同5 warm→speed10 infeasible→reset→good序列：原类与bridge下一次first-u误差0，原类对新实例也有完全相同1.029164343e-6差异。原reset清primal/dual warm历史、调用osqp_cold_start且保留workspace；具体数值差异来源未进一步证明，不能宣称已重建solver全部内部状态。未擅自改冻结baseline、重建QP或放宽1e-9。整体冷实例验收未通过。

原native double门保持FAIL。bridge Python CTest因fixture失败显示Not Run；随后分别直接运行initial/final实际15段输出的独立Python，两次exit0，各结果独占，不把直接PASS冒充正常CTest已通过。reset审计第一次编译缺PX4 PositionControl include，exit1日志保留；随后严格从实际compile_commands取同依赖重编exit0，再实跑exit0。审计不是删除失败门的理由。

## 可复现、保护及下一动作

编码前理论/构建/预算与preimplementation_contract、before_first_build manifest已登记。复现使用build指南§21正常源码配置，全新RUN，实际run.py保存argv/env/exit/log/XML，固定osqp1.0.0/OsqpEigen0.11.2、PX4 HEAD、GCC11.4/CMake3.22/Eigen3.4/GTest1.11/Python3.10.12/NumPy1.21.5/PyYAML5.4.1，不升级依赖。原22回归使用原pinned acados/venv/qualified库，默认GN/guard OFF不改。package_required_tasks.py只选择审计过33纯C++入口，source ROS/消息workspace、symlink-install、compile_commands；原unused geometry_proximity_candidate warning不改。完整case、source、compiled dependencies、critical input/library、artifact SHA及16文件scope/14历史树保护见本RUN actual_facts、protection_comparison_final、verification。

首轮保护断言失败保留：旧window-task/window-protocol/native三个symlink-install header指向本次范围内coordinate_transform.hpp，跟随source哈希由2e941f4a…变为6c6537c0…。独立旧artifact manifest确认三个链接文本均未变，改前header字节保存在core_before_change且匹配旧哈希；没有写旧安装树、重建旧二进制或修改旧结果。最终保护将三处显式登记为live-source aliases，历史14树36,614项中其余36,611哈希保持、三链接本身保持；旧symlink安装不能当旧版本immutable可执行环境。初始protection_comparison.json=FAIL与最终protection_comparison_final.json分开保留，不掩盖审计变化。

下一步保留冷实例FAIL与原double FAIL，补齐历史完整运行参数、原hold-last/垂直任务与共同传感器/执行残差资格，然后实施同任务、同窗口/时段/有限WAIT预算的proposed及三基线完整比较和必要消融。继续补连续恢复handover空窗/再规划；真实校准H、实际clock/owner/采用/50ms/WCET、触地/反弹/settle仍未完成。现有离线source-profile接口不是完整原任务，也不替代最终GOAL。[[GOAL:CONTINUE]]。
