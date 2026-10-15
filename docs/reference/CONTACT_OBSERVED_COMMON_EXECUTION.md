# 同一封存观测源的共同离线执行合同

日期：2026-10-13。编码前合同；新source reader/adapter在test/contact_observed_common_offline。复用现common runner、独立plant/native及三冻结baseline，暂不改其两shared runner文件，待原采样结束协调最小接线。原known-synthetic任务/FAIL、baseline源/参数、几何/OCP、owner门保持。

## 输入与域

只读取已封存CONTACT_OBSERVED_PREDICTION桥的packets/coarse/dense/gate/observations/bounds、metadata和derived proof；loader验证全部文件SHA与旧source输出manifest，derived proof唯一SHA为bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b。它绑定原stats1410b2ac…及qualificationd7b2edd…，后者continuous=false不改。所有原3005身份/mean/球/60,100endpoint保留；consumer不按误差、评价或GT选scene/q/bound。

五source身份固定为static310000001、constant310100001、heave310200001、rollpitch310300001、combined310400001；各epoch=1..5、sequence=tick+1、601tick、time=1000+.05tick。新20任务为3原baseline+P-FULL×5，方法均从COM(.04,−.025,−5)、v=0、原小倾角及hover14.715N开始，600控制tick/30s有限预算。无AUNC/PDET零球混用统计资格；P-FULL宽球空捕获照实保留。

source只访问估计/模拟观测字段，不读取canonical phase或未来GT。惯性NED预测复用到新UAV路径以原独立exact image-time simulated odometry/同NED噪声路径不变性为条件：linear/shifted/dynamic/actual-native路径差≤1e−12，原实测最大8.16e−14。原relative observation仍保留原采样B路径，不改写成新实际路径；消费的是已变换inertial mean，不能声称原relative observation在新路径重新采样。该传感器模型未证明实际相机FoV、range-dependent noise或真实odometry资格。

## 当前tracking反馈与时间

读完整raw coarse即使H0；raw valid=false时不构造任何mean/TargetStateEstimate/DeckMotionPrediction。valid=true时coarse[0]已经CA/SO3传播到origin：TargetStateEstimate的p/v取它，sample_time=origin，FrozenVerticalInput.estimator_state_age_s=0只避免原CV predictor重复加入observation_age；原.1s additional lead仍保留。tracking.estimate_age_s、attitude_age_s使用真实source observation_age；visual_fresh必须同时available、原update已接受(0/1/2)、raw valid。unknown age在invalid时按最后accepted observation计算，首帧无历史则明确未知并清估计。不得把当前mean对齐等同视觉fresh。

TargetStateEstimate零covariance仅复用该结构原有限性占位：实际冻结code只allFinite，不读它决定gain、QP、PIRMPC reference或任何概率。它不是KF covariance，不进入四渠道资格。H0不等同删除raw tracking mean：原baseline按真实visual/estimate age及max_prediction_age执行现成short-loss/hold-last/reset/recovery；invalid明确estimated_state/prediction reset。所有方法同source同tick输入，自己的UAV actual状态不同；COM→B与native转换复用原公式，feedback不取独立deck truth。

baseline PIRMPC得到原21 coarse position减当前实际B，转换只改变body-origin位置表示，不加/减UAV velocity；p/v/a、q deck-up→NED、omega/alpha NED原值保持，legacy horizon/trusted保留原数值但不是统计证书。short_visual_loss沿原VisualHandoverGuidance分类：当前不可用且距最后accepted观测>.5s且≤2s为ShortLoss，≤.5s为GraceHold，>2s/无历史为LongLoss；取原YAML，不把每个短丢帧都标成ShortLoss，也不延长原窗口/恢复/状态时限。

## 终端forecast与一般窗口

新的source-purpose显式kOfflineSimulationJoint，scope四渠道kSimulationJointContinuous，domain kCanonicalSimulationExactOdometry；全部artifact/qualification/derived proof SHA明确传入构造。supported且age0 accepted source才给四H=1/201dense，unsupported/stale/invalid给H0，不借旧known-synthetic输入补全。packet four stamps=now仅对新合格源，max observation/transport age=0，wholecaps严格(speed,acceleration,angular_speed,angular_acceleration)=(2,5,3,1)。error球逐原值匹配，不能改成0或缩小。

trajectory不调用known-synthetic generator，known_synthetic=false，采用独立observed exact-grid contract/proof。epoch_origin/source/evaluation=request_time=origin，node_times=原21 tau；node omega_D精确为原R_mean.transpose()*omega_N。core须显式验证新domain合同，不靠known_synthetic=true过旧solver validator。一般机会从原21/201对应全部20endpoint产生；不能按GT删除，不只枚举旧固定T=1014.65。H0/invalid交原ContactWindowTask有限WAIT→RECOVER→ABORT，空捕获保持20候选及必要原因，无witness/COMMIT。

缺tracker时使用冻结baseline原hold-last并清FF，不构造deck真值或新“默认有效”state。独立恢复若当前估计无效，不能解引用空mean或借GT更新相对高度；只能按原owner有效缓存/有限握手执行，并在原恢复budget内中止。所有old cache采用/空窗/失败/39-42、各脚指标、错误、完整wall timing与plant推进记录，不声称触地/着陆。

## 输出、保护与验收

新reader深复制source，controller不读取可变CSV；先完整加载/校验后任务启动。source来自旧持久档案且仅读不重复复制222MB dense。loader、adapter、packet identity、原20endpoint reason逐值记录/SHA；same-source across methods可重建。预计新20 actual raw350–500MB、gzip120–180MB，放/dev/shm，差异archive引用已持久133MB source archive与freeze baseline依赖并完成复原验证。

普通C++/独立I/O检查覆盖raw valid/H0/age>0/dropout、所有21/201映射、同packet、unknown SHA/NaN/frame/epoch/缺失suffix及深复制；非零age实测确认CV只加原.1lead，visual仍stale。loader可独立校验所有3005行，不用同一oracle证明资格。

实际20有限任务必须保存全部native/owner/adopted control/previous cache/actual plant/39-42/指标/失败/完整50ms统计、无源读写与GT控制路径。独立Python复用已有native/plant/math评价，并由封存观测source逐值重构控制输入，原baseline与P-FULL同源；数值门不改。相关模块与原冻结回归通过后同步共享文档。统计continuous source不证明execution或真实安全概率；real H=0/runtime=false/execution=false；GT仅sensor、显式原sealed offline source与独立plant/evaluation；无SITL/采集/实机/stage/commit/push。

实现说明：shared common_mission尾追加purpose/proof/source_epoch/feedback callback，默认旧值；source epoch仅控制owner身份，scenario deck只参与独立plant/evaluation。当前valid/H0完整coarse仍用于原tracking；invalid恢复无relative update，只原hold-last setpoint与有限原预算。来源20endpoint不删；严格H边界16个qualified unit origin仅19eligible，拒绝记录不通过扩大H补齐。固定20实际初态不重置，30s均未达到TestHeight，完整负结果与原相关FAIL见结果文档。
