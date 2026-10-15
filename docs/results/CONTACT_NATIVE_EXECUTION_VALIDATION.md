# 原生PX4离线执行适配：float参考通过，原double门保留失败

2026-10-11。状态 **NATIVE_FLOAT_REFERENCE_VERIFIED_WITH_DOUBLE_GATE_RETAINED_FAIL**；模块整体未qualified，GOAL未完成。当前实际仓库证据为`build/contact_native_execution_20261011`。原`/tmp/contact_native_execution_20261011`草案、13文件补丁、全部失败与历史证据保持只读。首次写入审批403未执行；用户回复恢复写入环境后，现有审批通道成功应用补丁并完成实际仓库新目录复现。没有工具改变本聊天可写目录设置，后续仓库操作仍经过审批；未stage/commit/push。runtime/formal=false、真实H0、joint registry EMPTY、实际触地未测量。

只编译只读PX4 HEAD 2ba5840a19ab00f92ce66ee5c09060745d3c6725的PositionControl/ControlMath/AttitudeControl及同源码原生成uORB DTO；kernel与HEAD字节一致，实际632编译依赖SHA登记。没有PX4/uORB发布进程、SITL、launch、production构建修改或基线算法重写。默认YAML自动提取参数不是历史冻结运行参数；COM定位点/理想rate loop/29.43 N映射均为明确synthetic假设，不是已辨识实际PX4执行域。旧task scale30协议只读。

## 实际实现和完整实验

NativePositionRateAdapter保存actual输入与desired q分别，调用原native PID/积分/antiwindup/推力和姿态逻辑；输出原nativenormalized量、rate及正物理T，NaN掩码保留，Inf/丢轴/XY不配对/非法q或dt/float溢出拒绝；所有失败nullopt清积分，不能返回旧command或推进plant。reset与失败后cold一致，非法scale显式构造拒绝。不把desired姿态直接写入actual plant，未增加±1.5裁剪改变原native限。

原/tmp的standalone_final为9/9 GTest与CTest1/2、exit8。实际仓库空standalone_repository再次configure/build exit0、9/9 GTest通过并重现同FAIL；添加独立float参考后空standalone_float configure/build exit0，native GTest 9/9与新float入口通过，完整CTest2/3、exit8，因为原独立native double参考门仍失败。334 actual控制记录，包括原掩码/叠加/饱和、antipodal、80积分时序、80固定seed和160完整区间，独立重算的23条rate误差超预登记5e-5，最大2.314115334e-4 rad/s。不放宽门、删除失败或变更输入；新模块整体未qualified，不能据此开始宣称冻结基线性能排序。

四个显式known-synthetic完整2s episode：position、velocity FF、acceleration-only XY+position Z、独立recovery；各40个native当次actual反馈控制/400个0.005s小步，合计160区间/1,600小步。前三末位置误差7.017、8.796、14.019mm，均小于共同初值110.567mm；recovery上升114.917mm。原39维sampled path最小margin分别.486944/.486957/.486951/.143025，未放宽原1e-8门；terminal42最小分别−38.7049/−38.6536/−38.7492/−13.5537，如实保留，不将恢复或高处tracking判为接触可行。独立Python从实际T/rate重放全部1,600步，最大state误差2.220446049e-16；C++独立long-double ZOH最大4.857225733e-17，均低于原1e-10门。16非法输入失败消费推进0，4非法scale拒绝，warm/reset/history检查通过。

Native AttitudeControl的下游隔离审计：给原actual输入和actual native desired q时，独立rate最大误差1.431555824e-8；actual desired q与actual thrust方向误差2.137411926e-9。支持差异在上游推力/期望姿态构造，不是用desired替换actual姿态。near-level float normalize/acos敏感性为待验证假设，局部混合精度diagnostic max3.152137272e-4仍未通过，**不能以该diagnostic替代原double FAIL**。precision_audit.json初始hypothesis陈述由attitude_isolation_audit.json限制；没有宣称已证明具体roundoff原因、域上界或执行残差资格。

## 新增独立float32参考

理论/构建增补先于code，原SHA见float_reference_contract.json。新增Python只从原输入、参数和自身积分历史重算PID、antiwindup、推力、desired q与actual姿态误差rate，不调用native库，不以actual内部量作为expected输入。原Matrix除法采用float reciprocal后乘法，dot使用原左结合scalar舍入；额外primitive断言区分double累加和float运算。新入口与原double入口分别注册；没有WILL_FAIL、改名、删除、修改原reference/fixture/native控制实现或5e-5预算。

334/334条独立float参考PASS，最大各字段绝对差2.384185791e-7；episodes160条最大3.725290298e-9，seed80最大2.384185791e-7。证明所测native float执行与独立参考在预登记预算内一致；NumPy/libm舍入并非bit-exact或完整域的formal误差证明。原double门仍有23条rate/max2.314115334e-4超限，不能把新增入口PASS当作原门通过、调整native源码或降低原验收。double差异的残差域资格仍欠。

## 原回归与失败保留

原contact-window新隔离12/12 CTest（200 GTest+3 Python）通过；原NMPC22/22 CTest、预检6/6与原固定ROLLPITCH/冻结HEAVE qualified replay exit0，包括原六场景/消融/warm-cold-reset/history与冻结A-CP失败断言。AGENTS source ROS+消息workspace、--symlink-install、compile_commands新隔离包级结果见actual_facts.json，审计33纯C++ targets，不运行launch/SITL。旧unused geometry_proximity_candidate警告不改。原solver/library/冻结请求/默认GN/guard OFF和全部历史不改。

首构建exit2因原uORB DTO所需visibility.h未强制包含；记录源后加入同PX4原visibility.h。随后link失败因原synthetic参数依赖DeckPlaneGeometry，补链接原只读source。初exclusive header generator在CMake重配拒绝旧目录，改为输入/输出SHA完全相同时验证复用；自manifest空文件误入SHA导致再次拒绝，仅排除自身，历史仍保留。以上不换DTO、算法或验收。

首实际suite exit8/new8/9通过：新测试const auto Eigen惰性表达式持有临时final_target，移动末误差误写203.595mm，独立原trace实算8.796mm；修复为Eigen::Vector3d值。旧源码/trace/XML/log保留，输入/controller/plant/阈值不变。全新standalone_final 9/9 GTest；原独立double FAIL仍保留。无法运行的依赖test、手动失败诊断与后续所有退出码保存。

## 当前仓库回归与保护核对

应用后再次从空目录运行：window12/12 CTest（200 GTest+3 Python）、original NMPC22/22、预检6/6及原固定ROLLPITCH/冻结HEAVE replay exit0；包括原六场景/消融/warm-cold-reset/history和原失败断言。AGENTS source ROS/消息workspace、symlink-install、compile_commands隔离build exit0，33审计纯C++ targets通过，565 GTest；colcon显示raw598=565+33，0 errors/failures/skipped，重复入口不累计独立样本。仅原unused geometry_proximity_candidate警告保留，无节点/launch/SITL。

此次window/NMPC/package并行回归负载下，多机会完整API153次：P95=47.223ms、P99=87.251ms、max102.090ms、6次超过50ms；solve144次P95=43.780ms、max94.001ms。旧52.576ms/1次和56.582ms失败保留。该测试仍仅通过原1s开发门，不是50ms实时资格或WCET；新native四段实验未测独立API WCET。不能通过空闲重测删除这些超时证据。

14文件白名单范围外dirty、Git index/HEAD/branch、PX4 HEAD/dirty状态保护PASS；13历史树32,556文件及原/tmp4,248 artifacts未变化。原controller/fixture/double-reference/全部cases与临时最终源逐字相同，三个native kernel与HEAD相同；实际新632编译依赖SHA登记。原请求/qualified库SHA未变。详见protection_comparison.json、source_and_case_invariance.json、source_manifest.json、compiled_dependency_manifest.json及最终artifact manifest；记录命令/config/env/退出码/日志/XML，不stage/commit/push。

## 复现与剩余工作

build指南§20给出正常仓库落点命令；本轮临时源构建额外显式传 -DPACKAGE_ROOT 指向原只读package。每个run.py操作独占保存argv/env/log/exit/elapsed。生成器empy3.3.4/pyros-genmsg0.5.8/PyYAML5.4.1，systemPython3.10.12/NumPy1.21.5，GCC11.4/CMake3.22/GTest1.11/Eigen3.4；原NMPC脚本使用其pinned venv/acados，不升级依赖。new source/compiled dependencies/artifact/proposed base manifest和全仓库/13旧树/index/HEAD/PX4 status保护必须核对。补丁只含6个新test源、理论/报告/指南/SYSTEM/NEXT/两README，不夹带stage/commit/push。

仓库应用与新目录复现已完成；下一步核定原double差异的执行残差适用域，保持原FAIL/输入/阈值与冻结基线，登记历史完整参数、定位参考点/COM杆臂及任务接口语义后做三基线公平完整时段和必要消融。唯一控制权/clock/50ms/WCET/真实参数采用/预测校准H、恢复handover空窗与再规划、实际window-inside/outside触地/反弹/settle均未完成。native耗时不是NMPC完整求解耗时，该新实验未记录独立API WCET；landing/contact/false-safe/rebound字段null。全部运行禁令保持。[[GOAL:CONTINUE]]。
