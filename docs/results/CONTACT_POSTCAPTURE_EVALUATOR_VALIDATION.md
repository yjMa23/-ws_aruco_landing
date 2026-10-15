# 接触后合成代理评价器验证

2026-10-12。模块状态为`SYNTHETIC_POSTCAPTURE_EVALUATOR_QUALIFIED`，仅ROS-free数学/执行评价，不是触地控制器或完整着陆任务。理论、I/O、33物理/四足几何、新合成接触/rate参数和验收门已在[理论合同](../reference/CONTACT_POSTCAPTURE_EVALUATOR.md)及[构建说明](../guides/CONTACT_POSTCAPTURE_EVALUATOR_BUILD.md)实现前冻结。修改限于新`test/contact_postcapture_offline`及专属文档；原controller、plant、模型、门、生成器、配置、index和失败输入未修改。

首触前直接调用原独立plant，每个未触完整小步与原step逐值相同、exact_zoh误差沿原1e−10门；事件由实际执行状态的最早closing足gap过零产生。首触后保留13维COM/q/实际omega，积分四足非吸引Kelvin–Voigt/Coulomb力、力臂力矩及显式synthetic rate响应。没有位置投影、状态重置、nominal candidate/GT endpoint注入、新命令、owner接管或接触确认。

隔离validation构建的新4/4 GTest、原plant12/12 GTest（2/2 CTest）退出0；独立Python实际完整重放退出0。27条h/h2/h4轨迹共56,085实际宏步、40,548触后宏步、88,826真正采用内部RK4段、18个首次事件和3,865次数值细分拒绝。独立重算所有真实段的force/13状态/RK4/full-vs-half/功/冲量/原39/42/golden/事件/步长收敛，结果：

| 独立误差或恒等式 | 最大值 | 冻结门 |
|---|---:|---:|
| 实际状态差 | 2.4132e−11 | 2e−9 |
| 接触力差N | 2.9200e−9 | 2e−6 |
| 功/冲量差 | 1.8594e−11 | 2e−8 |
| 首次事件时间差s | 6.9849e−13 | 1e−10 |
| 能量平衡J | 2.2032e−10 | .001 |
| COM动量Ns | 1.5099e−14 | 2e−9 |
| 角动量Nms | 1.4521e−13 | 2e−5 |
| 内部局部误差ratio | .998824 | 1 |

所有原末态h/h4分量、h/2缩放误差和冲量收敛门通过。再次fresh构建添加明确无全足脱离/窗口外断言后，85个actual输出文件与已独立重放的refined轨迹逐字节相同；这是复现证明，不新增统计样本。

八个synthetic fixture加一个原实际末态输入，各三分辨率。结果分类为15条`SURROGATE_SETTLE_CRITERION_MET`、6条`NO_TOUCH`、3条`WINDOW_OUTSIDE`、3条`OUTSIDE_DECK_FIRST_CROSSING`。这些是评价器物理性质/负例，不是任务成功率。LOW_SPEED输入确有全足脱离再接触；原REBOUND输入没有全足脱离，名字、输入和原错误期望均留存。单足先触产生实际角速度（coarse宏步最大约1.0503rad/s），没有用body-rate指令覆盖接触力矩。原39/42全程诊断与首次实际事件状态保留，触后soft penetration未改写原接触前门。

附加actual输入来自原known-synthetic general任务`method_3_scene_0`最后`NORMAL_ZOH/TERMINAL`小步的实际next，原accepted fixedT=1014.55s、cache_time=1014.50s/adoption292、u/old/epoch/source/33物理交叉验证和来源SHA均保留。其原cache额外1s延续在三分辨率全部NO_TOUCH。没有取恢复状态、没有改旧T或旧FAIL；该评价fixture不证明owner/watchdog准许续段，也不是观测链/新接触窗口证据。

首次development的27轨迹、二进制和所有FAIL完整保留。原fixed RK4跨越后续足端入碰时独立能量最大.019853024J>.001，MOVING_DECK/REBOUND/SINGLE_FOOT/SLIDING的末态收敛门失败。首次CPP另有错误“REBOUND必全脱离”预期及甲板外负例在首次事件前不应成功的错误测试断言；前者由独立force/integrator/event重放证实后只纠正期望标签，后者只修正测试断言。另一个首次独立输出因NumPy bool序列化退出1，日志保留；修复后独立完整初轮仍退出1并复现真正数值FAIL。物理输入/控制/新旧参数/h/窗口/门均未更换。

数值修复先登记理论补充，再仅加入内部跨gap零细分、RK4步倍增及能量局部检查；保留外部h/h2/h4和全部原门。独立重放确认误差消除。全轨迹normal reaction impulse含驻留支反力，不直接对比原单点首次impact J cap；原smooth J/E/separation与全过程接触力/功/冲量分栏保存，未宣称实际冲击或真实捕获概率。

小证据为`build/contact_postcapture_evaluator_20261012`，含精确命令/env/退出/log SHA、27行metrics JSON/CSV、独立完整结果、原失败、源码/依赖保护、actual输入来源/逐文件身份和归档manifest。raw/build在`/var/tmp/contact_postcapture_evaluator_20261012`，必要新/失败数据封存在`/var/tmp/contact_postcapture_evaluator_evidence_20261012/raw_evidence.tar.gz`；SHA及成员逐文件检查见小证据。不重复封存逐字节相同的refined/validation轨迹或旧大模型库。

未资格化硬件接触参数、PX4 rate响应、观测联合不确定性、真实采用命令的capture续段、接触时间窗口/完整owner/50ms或真实碰撞保持。后续主任务负责这些集成。所有`landing_success=null`、`real_contact=false`，真实H0/joint EMPTY和SITL/online/真实动态接触/采集/实机禁令保持。GOAL ACTIVE，离线阶段未ACHIEVED。
