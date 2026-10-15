# 仿真joint连续集合离线消费构建与验收

2026-10-13，prospective构建说明；当前尚未实现。理论见CONTACT_SIMULATION_JOINT_CONSUMPTION.md。必须先取得独立桥PASS及冻结derived-proof bundle，未具备时只允许准备文档/原失败复现。

## 数据流与落点

只读原995数据/artifact/qualification/桥source及固定5 export → 已验证loader核验bundle与传递SHA → 转原ContactPredictionPacket与全部20endpoint → 显式新purpose的guard/candidate/window/delay/general → 原solver/coverage/owner → 独立评价。main共同runner与SYSTEM/NEXT由parent维护，本模块不改它们。

最小修改文件为contact_prediction_guard、contact_terminal_candidate、contact_window_task、contact_delay_prefix各hpp/cpp及test/contact_general_window_offline/general_opportunity_input.hpp；新增专用test/contact_simulation_joint_offline。旧默认构造、冻结baseline、原门及FAIL保持。仅public中文Doxygen解释scope与副作用，复杂omega身份处说明为何同向检查；不改相邻格式/无关模块。

## 环境与构建

沿已有ROS-free terminal offline CMake/GTest/生成acados依赖，C++17、Eigen3、GTest、GNU11.4.0/CMake3.22，Release，禁止fast-math，FE_TONEAREST/IEEE754沿原门。数学guard专用测试可链接原32 math库相关source；actual candidate/window目标沿原contact_general_window_offline或terminal offline配置，生成模型不变。依赖实际路径/版本由RUN记录，不能引入未记录全局缓存。

新增build/raw优先新空`/dev/shm/contact_simulation_joint_consumption_20261013`，先保存mount与执行探针结果；本机shm无noexec。持久证据在repo新RUN保存小报告及压缩包，/var/tmp预算留共同raw归档。不改系统mount、不清理任何旧证据。构建不得和完整任务时限采样重叠；双线程上限。

实现后冻结专用CMake再把实际完整命令写RUN，先configure/build，再actual固定输入测试，再独立Python重放，再相关旧window/owner/guard/coverage/rollout/terminal/delay回归及当前安全包colcon协议。每次输出新路径，所有日志/XML/错误保留。既有安全包33目标571GTest/604colcon只归其修改前精确snapshot，不能迁移到新scope源码。

## 先锁I/O再实测

构造purpose与expected derived-proof SHA必须显式，新scope packet保留原artifact SHA并增加qualification/proof/domain身份；loader拒绝未知bundle、wrong传递source、混合/unsupported/H0/OOD/runtime。构造SHA是已验证loader的身份pin，guard不读取磁盘或宣称验证统计证书。所有默认调用仍旧KnownSynthetic/空proof。

原scope拒绝、真实nonzero omega forward-roundtrip拒绝须先保存actual负例，再新scope同输入同向逐字段验证；原KnownSynthetic一ulp拒绝保持。新scope不得加epsilon或把重新造forward omega当原观测。

固定数据测试不依结果挑origin：全五预先最小test seed、每个601origin、每合格origin201点和20endpoint，全拒绝仍H0/无payload/20失败标签。独立脚本不import C++公式helper，复核所有mean/四球/point mapping/scope/proof身份和原39/42结果；GT仅独立评价。新位置球大于5mm的gap必要空集保留，不能放门、缩球或丢候选。

完整验收要求actual与independent均通过、新负例正确拒绝、旧相关回归完整记录、SHA一致及旧FAIL/HEAD/index/baseline不变。此模块只离线合法输入消费，不产生runtime资格、真实概率或着陆成功。GOAL保持ACTIVE。

编码前资格更新：root完成桥独立验证，derived proof冻结SHA为`bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b`，路径`build/contact_observed_prediction_20261012/derived_continuous_proof.json`。本次只登记该唯一proof；新purpose的expected SHA必须与此完全一致，仍由已验证loader显式传入；未知expected本身也拒绝。consumer age必须exact0：packet四时间=now、maximum_observation/transport age=0；旧KnownSynthetic age门不动。故新scope重复消费到未来Ta必须重新提供fresh source，不能为旧packet扩age；旧delay临时guard显式透传身份但新age0 stale依旧拒绝。

观测trajectory入口扩展（编码前追加，root授权）：原solver::validate_request无条件调用TerminalSyntheticDeckTrajectory::validate，原入口只允许known=true/EXACT_SYNTHETIC_NODES。新估计mean保持known_synthetic=false，唯一新prediction_contract为 `OFFLINE_SIMULATION_JOINT_DERIVED_ESTIMATED_NODES:bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b`。validator只为这个精确false-known合同沿原21node/有限/unit/time/grid/H1数值门开放，并额外要求evaluation_time==source_time exact age0；unknown/mixed true-known+新contract/错proof/非零age拒绝。candidate还必须检查purpose对应knownflag/contract，完整统计来源仍另须guard/proof。它仅证明有限估计mean合法，不证明truth、安全概率或运行资格。原结构/serializer不变，history已逐值比较contract/provenance，跨domain cold与same-request身份不放宽；无需改solver数值实现或模型。其原真实false-known拒绝必须先actual负例，之后新source/跨domain/unknown/age负例及旧默认数值回归。

必要空集lemma与身份floor（实现前追加）：当前proof绑定的四球采用完整product-set稳健解释，不从统计事件推断独立性。固定一个原foot的mean orientation及其他误差为0，deck位置球包含沿单位normal的±rho*n；两成员的gap差为2rho。同一foot原terminal42同时要求gap≥0和gap≤.010m，因此rho>.005m必无鲁棒可行状态/控制；其他误差不能删除这两个成员。rho=.005只是不被本必要条件排除，不能称可行。仅新purpose在terminal实际guard.prepare后、solver前，以kUnreachable/ROBUST_GAP_NECESSARY_SET_EMPTY拒绝，reachability保持未计算/NaN，不伪填球数值；原known sphere筛选、门与20候选输入保持。它是当前球模型的必要空集，不是真实物理机会不存在。

当前唯一proof全coarse和连续position球均≥.05199825531284588m。guard仅为新purpose校验这一已封存min floor，拷贝proof标签但将rho置0/低于floor必须scope拒绝；已验证loader仍须核对完整source/export SHA并忠实映射所有mean/四球，floor和字符串不替代完整loader验证或加密证书。原known-purpose不受此floor影响。先构建没有floor/lemma的当前scope版本，保存实际零球标签伪标FAIL与原真实first-source candidate未被必要条件早拒绝的FAIL，然后加入这两个最小检查并新路径PASS；rho=.005及nextafter边界只用独立数学lemma测试，不伪造统计低球正例。

全源数学映射夹具澄清（2026-10-13，新增实现前）：原导出固定first accepted tick19的x0/previous，在STATIC tick22当前估计节点下实际触发旧initial geometry门，两次原FAIL及partial输出保持。该固定状态并非共同任务实际plant，后续完整固定状态分支逐origin忠实记录validator/general拒绝，不修改输入或声称修复。另新增明确命名estimated_current_mean_math分支，只从每origin当前sealed mean/rotation构造显式离线相对状态：COM=current_p+R_current*(0,0,.202)，body旋转=deck旋转*Rx(pi)，COM速度=current_v+current_omega_N×(.202*normal)，body rate=R_body^T*current_omega_N；previous/control采用原hover thrust及该当前body rate。该状态只为当前anchor数学查询，非GT/未来状态/执行残差，不送共同runner、不推进plant、不作原失败输入替换或控制资格。两分支保留原完整201点/21coarse/20供应端点；一般helper按原absolute严格H谓词实际记录generated 0/19/20及拒绝理由，不加时间epsilon、不挪末端点。独立映射分别核对夹具字段、原39/42及完整源数值，actual共同20仍使用原5m initial。

## 实际复现记录（2026-10-13）

上述before-code副本已封存在`build/contact_simulation_joint_consumption_20261013`。本轮CMake配置/编译/actual/independent/相关回归/纯C++包每次完整argv、环境、退出码和日志SHA都记录在同名`.process.json/.result.json/.log`，旧negative与partial输出保留。source/依赖snapshot与manifest对应每个实际build，不把事后新源误归旧二进制；before_gate两个window文件校正说明单独保存。

消费器运行必须先核derived-proof、metadata/export_result/source_validation SHA，再核export_result中每个实际输入文件SHA，以及显式`--source`目录原共享七文件SHA（固定5测试episode与其原995同文件，核验不重跑统计）。通过后才启动C++producer；new output directory必须不存在。`--fixture fixed_first_state`保留first tick19固定x0/previous的真实initial-path拒绝；`--fixture estimated_current_mean_math`仅当前估计域数学接口，来源/球/端点不变，不输入共同任务。独立脚本的同名`--fixture`核对状态字段、全403005转换、全60100供应端点、原39/42及严格生成端点。

示例参数路径以本轮为准（每次复现换成新空输出路径）：

```text
python3 test/contact_simulation_joint_offline/run_simulation_joint_export.py
  --proof <repo>/build/contact_observed_prediction_20261012/derived_continuous_proof.json
  --export <verified-export> --source <original-shared-source>
  --binary <new-build>/contact_simulation_joint_export
  --fixture estimated_current_mean_math --output <new-output> --report <new-report>
python3 test/contact_simulation_joint_offline/test_simulation_joint_independent.py
  --export <verified-export> --actual <new-output>
  --fixture estimated_current_mean_math --output <new-independent-report>
```

原related hierarchy 15CTest、delay2、terminal22与安全包33-target全部实测通过；包为571独立GTest+33CTest wrapper=604 colcon计数。严格包选择仍排除Python业务/launch/integration/节点/飞行，只执行审计纯C++测试。固定request回归是离线输入重放，不能称新闭环或着陆成功。完整结果见`docs/results/CONTACT_SIMULATION_JOINT_CONSUMPTION_VALIDATION.md`。
