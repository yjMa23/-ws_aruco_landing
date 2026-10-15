# PX4原生位置／姿态内核的离线物理执行适配

2026-10-11编码前协议；本模块是冻结基线公平对照的执行依赖。仅ROS-free、显式SYNTHETIC_DEVELOPMENT，不是实际PX4接口、执行辨识、触地或冻结基线比较资格。原Rule/Relative MPC/PIRMPC、task、solver与全部历史证据只读。没有节点、uORB发布、飞行器进程或SITL。

## 问题、来源与适用边界

原node将位置、速度及加速度掩码交给PX4，再由位置PID、thrust-to-attitude和姿态控制产生body rate。直接用人工PD代替这一链不能代表该接口。离线target只编译外部只读PX4 PositionControl.cpp、ControlMath.cpp、AttitudeControl.cpp，源码HEAD固定2ba5840a19ab00f92ce66ee5c09060745d3c6725；源及实际编译头SHA登记。uORB DTO从同源码msg和原生成器生成，不能读现有SITL build缓存或替换消息。保留原源码版权/许可证，不修改PX4。

当前参数取同源码YAML默认值并自动生成常量/出处：位置P=(.95,.95,1)，速度P=(1.8,1.8,4)、I=(.4,.4,2)、D=(.2,.2,0)，速度限(12,3 up,1.5 down)m/s；thrust min=.12/max=1/hover=.5/XYmargin=.3，tilt45deg，decouple=1；姿态P=(4,4,2.8)，yaw weight=.4，rate限(220,220,200)deg/s。**默认值不是历史冻结飞行参数快照**，实际airframe及运行参数覆写未资格化。本轮不运行三基线性能排行；后续必须完整保留原FINAL_DESCENT停用MPC/并行规则、PIRfuture-only position等任务语义。

## 输入输出与时间

输入为显式当前COM NED位置m/速度m/s/加速度m/s²、Hamilton wxyz FRD→NED单位四元数、TrajectorySetpoint位置/速度/加速度及yaw/yawspeed、正有限dt∈(0,.05]s、显式正有限N/normalized推力尺度。COM代替定位参考点是本实验假设，真实PX4 body-origin杆臂尚未辨识；不能沿用为在线结论。位置、速度、加速度NaN表示关闭该通道；Inf非法。每轴至少一个控制目标，XY掩码成对；测量全部有限且float可表示，单位四元数误差≤1e-8，不修复非法q。转换为native float后归一化q，dt最多50ms只是本adapter测试域，native算法dt无新调参。无真实clock/sequence/timeout采用资格，调度/所有权由上层负责。

输出optional：native实际内部velocity/acceleration/normalized NED thrust、desired FRD→NED q、body thrust negative-Z、body FRD rate rad/s、physical T正N及原native默认限。desired attitude和actual measured attitude分别保存，绝不能将qd写入plant当作已经采用。native输出rate不再裁剪为NMPC的±1.5rad/s；未来共同执行模型的限幅必须显式登记并分别保存command/applied，不能暗中改变基线。

失败无output，清native速度积分；reset同样清积分，使下一有效输入与cold实例一致。不保存/返回上一成功命令，不推进plant。无fallback/复用旧命令。无跨线程所有权或真实接口采用证明。scale非正/不有限构造抛invalid_argument；update无预期异常，失败入口无外部副作用。

## 数学及单位契约

p-sp反馈产生v-pos=Kp(p-sp−p)，有限v feedforward相加，native constrainXY优先位置分量，vz限[-3,1.5]。a-sp=有限feedforward+Kv(v-sp−v)+I−Kd a-measured；积分和antiwindup严格调用原源码。native g=9.80665f，decouple=1时b3∝[-ax,-ay,g]，tilt限45°。Fz-normalized=az*hover/g−hover，再按b3的NED投影转换negative collective，应用native min/max/XYmargin及抗积分饱和。

ControlMath以b3=−thrust/|thrust|、yaw水平轴叉乘建立desired R；AttitudeControl使用当前actual q与desired q的reduced tilt和yaw-weight quaternion error，并把NED yaw-rate前馈用actual Rᵀe3转换为FRD。rate使用native限，不忽略实际姿态误差。

physical T=−thrust_body.z*scale，ideal-rate plant执行m vdot=m*g_model*e3−T*R_actual*e3，qdot=.5q⊗[0,omega]。共同实验scale=m*g_model/hover=1.5*9.81/.5=29.43N；只是显式理想hover映射，不是辨识。native g9.80665与冻结模型g9.81均保持，native acceleration归一化存在约0.034%的已知差异。先前task试验scale30协议不改，本轮不把两个协议合并为比较。

## 验收（编码前冻结）

1. 零误差hover T=14.715N、FRD rate0；位置/velocity/acceleration掩码、P+V+A叠加、yaw持有及前馈、native速度/推力/tilt/rate饱和均保存actual量。独立Python double按原公式计算PID、抗饱和、姿态转换与rate；native float对照绝对5e-5（输入单步幅值≤200，回归固定样例及固定seed80组），该预算只适用于native float软件，不放宽原NMPC、path/terminal或plant门。
2. 丢轴/单XY掩码/Inf/无效测量/q/dt/float溢出/非法scale拒绝；失败无output、reset与失败后cold对照；不存在failed plant推进。高加速度测试验证原native限，不更换失败输入或提高手动限。
3. 四类显式known-synthetic固定2s/40周期、dt=.05：position、velocity FF、acceleration-only XY+position Z、independent recovery。每周期以当次actual测量重算native output，ideal plant10个.005小步，保存全部state/control/native quantities，独立RK4及原long-double ZOH对照≤1e-10；运行完40周期且有限/原physical控制界无违反，末位置误差小于初值（tracking）或上升至少50mm（recovery）。不要求接触terminal42通过、不接collision。记录原39/42负margin，不能宣称landing成功。
4. 新standalone及独立Python、原contact-window12门、原ROLL/HEAVE和NMPC22门、AGENTS隔离symlink-install/compile_commands纯C++回归，全部保存命令/配置/退出码/日志。十三历史树、scope外dirty、index/HEAD保护；外部PX4源码/head/status保护。失败证据保留；输出目录独占。

仍欠：历史冻结运行参数、完整三基线任务与新方案公平对照/消融、全连续恢复/重规划、实际采用延迟/clock/50ms/WCET、真实预测联合校准H、实际触地/反弹/settle。全部运行禁令保持，真实H0；本协议不授予任何在线安全概率。

实验输入补充（fixture已编码、首次构建及运行前登记）：tracking初态(.04,-.025,-.5)，roll=.005/pitch=-.007，target(0,0,-.6)；velocity FF target以(.1,-.03,0)t平移并给同速度；acceleration-only XY显式测试输入(-3px-2vx,-3py-2vy)，Z仍position，不代表冻结MPC。recovery初态Z=-.227、targetZ=-.35。每段2s/40/400，质量/重力及原几何不改。

本协议源码首先在/tmp隔离验证，尚未整体通过：9/9 GTest通过，独立double native控制门23条rate超5e-5、max2.314115334e-4，因此不得宣称模块资格或冻结基线对比完成；具体事实与保留失败见对应报告。旧原模型1e-10门未改。编码前协议原始SHA、fixture构建前补充及后续修复记录均保存，测试输入和阈值未改。

## IEEE float独立参考增补（实现前登记）

原double ideal control门5e-5保持独立原FAIL门，不替换为预期失败、不放宽/删除/改输入。新增另一独立Python参考精确建模原native float32运算：状态/参数float转换；sum/product/差分每个原scalar步骤round-to-nearest；Vector.normalized由同源码Matrix scalar除法定义为先round(1/norm)再乘，不能按NumPy向量逐元素除法；acos/sin/cos的float中间值和float PI转换保持；原PID积分/antiwindup/XY与tilt/thrust限、Hamilton q、actual/desired分离及yaw feedforward不改。它从相同全部actual记录独立重算，不能调用native库或取actual内部量作为expected输入。验收仍绝对5e-5，NaN掩码相同，独立实际plant原1e-10不变；double ideal差异同时保存并仍报告FAIL，新增float参考通过不等于double ideal域或真实PX4资格。

首先在当前仓库源码空目录standalone_repository重现原9GTest与double FAIL；新增reference独立注册到同leaf CMake，从新目录standalone_float运行两个原入口和新增入口，原两个入口不得改名/删除或变expectedFAIL。新增unit校验vector reciprocal-vs-division以及dot左结合舍入，保留触发5e-5的原334条记录。doc/build更新先于新code；测试结果及原failure/source/threshold原证据只读，整体qualification仍受未通过门限制。

实际结果：本增补的实现前登记SHA在build/contact_native_execution_20261011/float_reference_contract.json，随后空standalone_float完整三入口运行：原9/9 GTest通过，新增float参考334/334、max2.384185791e-7低于同5e-5；原double门仍FAIL、23条rate/max2.314115334e-4，完整suite exit8。新参考使用NumPy float32逐scalar运算，所测libm/编译域内满足预算，不声称bit-exact或全域roundoff证明。实际1,600步动力学重放max2.220446049e-16低于原1e-10，全部原输入和native/plant实现不改。仓库应用及新目录复现已完成，原/tmp证据和403失败保留；整体native资格、冻结baseline公平比较和真实执行仍未完成。
