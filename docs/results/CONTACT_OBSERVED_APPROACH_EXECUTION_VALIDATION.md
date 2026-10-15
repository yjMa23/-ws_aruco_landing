# Development 观测预测上的实际接近与有限缓存执行

日期2026-10-14，状态 OBSERVED_APPROACH_REPLAYED_WITH_FINITE_SOURCE_ABORTS_AND_KNOWN_REGRESSION_FAILS。GOAL ACTIVE，完整离线未ACHIEVED。仅 test-only proposed 接触前路径；运行禁令保持，无ROS发布/实机/新controller test。参见[合同](../reference/CONTACT_OBSERVED_APPROACH_EXECUTION.md)、[复现指南](../guides/CONTACT_OBSERVED_APPROACH_EXECUTION_BUILD.md)。

## 修改与实际结果

新入口复用原 Rule/MotionPredictor、分段下降和PX4原生位置/姿态 primitive；采用前单独投影保留原控制球及绝对/增量正余量，并实际验证原Continuous Coverage。原冻结基线、core、package CMake、noise/dropout/30s/.5m TestHeight/33物理/39路径/42终端/age0/H≤1不改。初始5m实际状态在101个未资格bootstrap周期中连续执行，没有在首个合格来源时reset。第一次缺少caller的水平prediction导致native target missing，原FAIL/源码/已执行bootstrap保持；补齐原MotionPredictor后重新在新目录跑同输入。

原development c70 proof输入，五任务实际运行和独立重放退出0；新2GTest只是附带的实现/协议检查，不替代下表实际数据。没有一般终端窗口/COMMIT/NMPC执行，本模块只交付接近/缓存/有限退出。

|来源|实际步|新采用控制|合格缓存周期|结束t−1000(s)|结束原因|最后高度参考(m)|
|---|---:|---:|---:|---:|---|---:|
|STATIC|2278|158|40|10.95|QUALIFIED_PREFIX_EXHAUSTED|1.459305|
|TRANSLATION|2278|161|38|10.95|QUALIFIED_PREFIX_EXHAUSTED|1.421653|
|HEAVE|2257|158|38|10.85|QUALIFIED_PREFIX_EXHAUSTED|1.467716|
|ROLLPITCH|2278|161|39|10.95|QUALIFIED_PREFIX_EXHAUSTED|1.411814|
|COMBINED|2278|161|38|10.95|QUALIFIED_PREFIX_EXHAUSTED|1.413669|

总11369actual步、799native/投影/完整rollout请求、193 H0期间immutable合格缓存周期；799完整1s请求中275有footprint下界负值，全部原始输入/200cell完整负值保存，再选择明确.05s整数边界的最大连续可行前缀110..190cells，另524完整200cells。较短计划不改写完整FAIL。原native的5个slew违规请求原样另存；actual adopted controls的39逐步负样本0，所有11369步terminal拒绝，终端commands0、landing_success=null。101个bootstrap周期不称鲁棒安全路径；2.35s长丢帧超原H1缓存支持后有限中止，不延H或事后填command。

## 独立检查及时间边界

独立Python从原封存dense源重构完整159800cells及选中前缀，累计310990 Decimal严格cell/curvature检查；原39/42下界差1.364242e−12，rollout mean1.776357e−15、球1.301043e−16。全部实际步骤用独立exact-ZOH及独立deck/point公式复算，最大state8.881784e−16、39/42/gap4.547474e−13，原native float2.980232e−8。另799次COM→B测量/原分段下降参考检查最大8.881784e−16。缓存源origin/controls/previous/adoption/expiry及实际管内检查全部通过，无重新打时间戳、GT controller输入或填补失效future。

1098控制决策API周期含5个结束tick：mean/P95/P99/max=5.900929/9.406510/9.752680/14.435600ms、0个>50ms。799实际新请求子集mean/P95/P99/max=8.109037/9.493139/9.784975/14.435600ms。101 bootstrap/193 cache/5abort时间另存 `independent_signals.json`，不得以廉价H0周期掩盖候选时间。边界含forecast、native、guard、完整/前缀Coverage及候选证据输出，测量至控制决策末；初始化Source解码、此前sensor/estimator/export生成、事件输出末尾、plant积分和退出后的封存不在此API内。没有完整观测→终端→owner交付/WCET资格；原6次及后来所有50ms FAIL不由本组0miss替代。

## 相关回归与全部FAIL

原native9GTest、Coverage23、rollout18及native float reader通过。冻结vertical与bridge各8GTest中各1FAIL，原ideal-double native reader FAIL，CTest9项4通过/3失败/2依赖跳过、退出8，不能称全回归绿。直接独立读者重放已实际生成的15vertical/15bridge episode完整数据退出0；其事实仍包含原locked WAIT再下降/150path负样本、MPC reset→fresh差1.02916e−6>1e−9、native ideal-double最大.0002314115>5e−5。原source/header全部SHA同，不修改失败断言、门或冻结baseline。直接reader漏参数/错误reference两次退出2也保持。

按AGENTS另用全新目录实际colcon build/test/test-result完成33审计纯C++ targets、571GTest/604colcon，0error/failure/skip；77实际package对象/1263依赖/33binary与30运行库记录另存package档案。新proposed两test为单独入口，不算入package33/571；原低层22本轮未重跑，资格仍归原snapshot。当前新实际54对象/819编译依赖及运行库条目、6binary/10实际运行库完整SHA记录。旧core/基线及所有dirty保护，索引6301746b7461e84499fdbf2ef23792a2a5f6bf73a114dfa9a0cb6d445737bbbb不变，无stage/commit/push。

## 证据与限制

RUN `build/contact_observed_approach_execution_20261014`，actual raw `/dev/shm/contact_observed_approach_execution_20261014/actual_horizontal_prediction`。全部命令/配置/退出/log、失败首轮、完整请求/轨迹/native/事件/39/42/timing及独立输出保存。主持久标准xz档案77039804B、SHA062b5dbbd544e50534d6c66ce4dc804a957472e8dab194a9e1de306645a100b3，1436 payload/535944481B已实际完整恢复、文件fsync/重新读SHA通过；路径 /var/tmp/contact_observed_approach_execution_evidence_20261014/raw_evidence.tar.xz。追加package独立档案8048632B、SHA4b8c176730bf330b31a538ae76ddd1785863fd99c1fd95b19e7742526ff2a6a7，1043文件/68703361B实际完整写入/fsync/读SHA通过；同目录package_evidence.tar.xz。

development 来源仅用于开发，原cal/test不重拟合，新controller test未生成；统计模拟域条件不是真实安全概率，realH0/runtime/execution-residual/formal=false。尚未到原.5m TestHeight、没有终端机会/RECOVER/COMMIT/触地。下一步需要长视觉失效后的传感器粗恢复/有限续接合同、同输入终端活化与恢复后重选，原数值失败/完整上游计时/独立新controller评价及公平接触比较仍待验收。
