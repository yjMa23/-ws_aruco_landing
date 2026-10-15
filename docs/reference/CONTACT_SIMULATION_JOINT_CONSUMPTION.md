# 仿真联合连续集合的离线消费合同

2026-10-13，编码前设计。当前仅文档，尚未实现或消费。必须等原995源/固定5 test episode的桥独立审计通过且derived-proof bundle冻结，才能启动实现和使用。原grid artifact的continuous_time_qualified=false、execution_residual_qualified=false/real_H=0/runtime=false保持；本合同不修改估计器、noise、原概率、原FAIL或物理/数值安全门。

## 问题、假设与资格链

当前guard仅接KnownSyntheticDeterministic或拒绝Runtime；candidate硬接KnownSynthetic、window只传epoch，delay prefix两个临时guard也硬接KnownSynthetic，一般机会helper只接受旧两个purpose。将统计仿真结果转标deterministic会改变数学语义，故需显式新offline消费域。

资格链必须是：原calibration artifact SHA `1410b2ac52f2d8411c4e3e3b37f59b8730277c00fabb8df5d5d204df06cdd868` + 原qualification SHA `d7b2edd197cc5a4ed1015583522cbd1ea31ff57af4a0e53032d34fe0142308ad` → 独立通过的桥source/assumptions/caps/数学结果 → 冻结derived-proof bundle SHA → 已验证离线loader → 新scope packet → guard → 全20一般端点 → 同请求binder/原rollout/owner → 独立执行评价。hash只是身份，不能单凭字符串推断证书。调用者必须先通过loader对bundle及其全部传递依赖进行SHA/schema/domain/资格核验，才给对象expected proof SHA。guard本身不读文件或重算统计资格。

原统计事件是同域exchangeable完整episode中supported-origin、21网格、四渠道联合误差覆盖；不是给定历史的条件安全概率、确定性全集证明或真实世界概率。derived bundle只能记录：在原网格联合事件成立且canonical whole-motion/exact-odometry假设成立时，由桥已给公式推导实数区间球包含。原概率语义与失败仍保留。仿真H1是该条件传播的适用时域；真实H始终0。

适用域只为原五canonical固定profile、原20Hz/noise/dropout/exact image-time B odometry、已冻结estimator/supported-origin规则；控制消费者不读scene/phase/GT判断资格。桥只能从当前观测估计与封存球重建mean；unknown/OOD/unsupported/invalid source保留H0和拒绝，不替换观测/球/失败episode。GT仅sensor或显式offline数据/独立评价。

## 精确输入输出与最小接口

拟新增purpose `kOfflineSimulationJoint`、scope `kSimulationJointContinuous`、domain枚举 `kUnknown/kCanonicalSimulationExactOdometry`。旧枚举值不重排；四required渠道必须全部为新scope且0<H≤1s，不得混合deterministic/marginal/unknown。position frame必须LocalNED、clock必须Synthetic；whole-motion必须是derived bundle锁定的(2m/s,5m/s²,3rad/s,1rad/s²)，不得扩大caps救援。

ContactPredictionPacket保留artifact_id/provenance与原artifact_sha256，增加simulation_domain、simulation_qualification_sha256、simulation_derived_proof_sha256，默认unknown/空。这些身份也进入candidate的逐字段packet_same；同旧标签但新proof/domain/payload不能复用缓存。loader只有桥accepted且supported的完整packet才赋新scope/H1，全部拒绝origin仍按原H0/无dense保存。

构造参数尾部显式透传：

```cpp
ContactPredictionGuard(epoch, clock, purpose, expected_derived_proof_sha256 = {});
ContactTerminalCandidate(epoch, purpose = kOfflineKnownSynthetic, expected_derived_proof_sha256 = {});
ContactWindowTask(epoch, policy, purpose = kOfflineKnownSynthetic, expected_derived_proof_sha256 = {});
prepare_contact_delay_prefix(current, adopted, allow_terminal_tail = false,
  purpose = kOfflineKnownSynthetic, expected_derived_proof_sha256 = {});
generate_contact_opportunities(input, now_s, purpose, expected_derived_proof_sha256 = {});
```

新purpose要求非空合法expected proof SHA和Synthetic，packet proof必须逐字符等于对象锁定SHA，原artifact/qualification逐字符匹配锁定身份，domain/四scope/完整suffix均一致。旧purpose不消费新simulation身份，不得把新统计artifact转标KnownSynthetic；Runtime继续无joint/execution资格，全部拒绝。旧调用省略新增参数，旧known-synthetic数值路径与门保持。对象purpose/proof绑定不可由单次request改写，reset只改变epoch/generation，不变资格。Runtime不得建offline candidate/window。

输出仍是原ContactPredictionUseResult/contact_input/margins，runtime_qualified=false；Accepted仅表示合法离线输入，负margin仍保存。窗口/候选/witness/owner/command输出和原39path/42terminal要求不变，不以新scope证明可达/安全/落地。全部20原coarse端点保留；所有source时间用原origin+原tau，不借正tolerance扩H或移动端点。

## NED角速度的逐字段身份

原guard转换为 `omega_D = R_mean.transpose()*omega_N`，球变为 `r_omega_D=r_omega_N+2sin(r_R/2)||omega_N||`。bridge输出真实估计NED omega后，candidate/delay若检查 `omega_N == R*omega_D`，一般存在R*R^T舍入差，合法同源输入会被拒绝；不能靠epsilon放宽。

新scope的名义节点必须由同一mean转换：位置、速度、q(允许同旋转±q)逐字段原值，deck omega恰为同一 `R_mean.transpose()*omega_N` 计算值。身份检查方向与guard相同且逐字段`==`；coarse desired contact position/velocity继续精确0。旧KnownSynthetic源仍使用原forward-exact门，原一ulp异常仍拒绝。

拟在guard增加一个共享纯数学静态mean→nominal-node身份检查，candidate和delay复用，避免两处转换方向不一致；它只检查数值同源，不证明统计或权限资格。所有资格仍由实际guard ingest/prepare控制。单位和帧保持NED m/m/s、deck-up→NED SO3 rad、NED rad/s输入、deck rad/s输出；不增加姿态硬约束或改消融映射。

## bundle冻结前置

新derived-proof bundle至少绑定：schema/purpose/scope/domain、原artifact/qualification SHA、桥理论及所有执行source SHA、全995源验证结果SHA、固定5独立dense/endpoint结果SHA、loader/source manifest SHA、canonical profile/exact odometry/supported-rule/20Hz/noise/dropout假设、coarse及offgrid数值预算、whole-motion caps、derived simulation H=1、real_H=0/runtime=false/execution=false。原artifact文件不修改。任何缺失、SHA不一致或独立结果FAIL不得发消费身份；bundle SHA冻结后不得为让用例通过修改它。

## 先复现再实现的验收

1. 保留当前tree/source SHA及旧571/33包snapshot。新空RUN固定原scope拒绝和一个真实nonzero omega原forward-exact失败请求；不以test手造GT替换真实观测。
2. 普通C++验证purpose×四scope组合、每渠道H0/nextafter(H)边界、unknown/missing/wrong artifact/qual/proof/domain、runtime/ROS/frozenB/OOD/unsupported、完整suffix与缓存身份、reset/sequence/stale失败清缓存，全部无可消费payload。
3. 从已验证loader固定5 test episode的全部601origin消费；accepted+supported原201dense进入guard，拒绝origin无payload/H0但原20行仍保留。分别保存mean/球转换、42/39原约束结果、所有端点与失败分类，不调球/门/原输入。
4. 独立Python不导入C++helper，复核NED↔deck向量/角速度球与SO3身份、原统计/derived proof传递SHA、完整5×601标签/H/全20端点和guard各origin拒绝原因。正例只证明合法输入；原位置球>5mm的robust gap空集必须保持失败，不能称着陆成功。
5. 实际candidate/window/delay/general调用链与旧相关回归，在新隔离源码snapshot运行并封存。构造函数编译成功/GTest通过不替代上述实际输入和独立重放。保存命令/环境/退出码/日志/XML/source/dependency/bundle/data SHA，旧FAIL不覆盖。

**状态：设计待derived-proof冻结，未实现/未消费。GOAL ACTIVE。**

编码前资格更新：root完成桥独立验证，derived proof冻结SHA为`bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b`，路径`build/contact_observed_prediction_20261012/derived_continuous_proof.json`。本次只登记该唯一proof；新purpose的expected SHA必须与此完全一致，仍由已验证loader显式传入；未知expected本身也拒绝。consumer age必须exact0：packet四时间=now、maximum_observation/transport age=0；旧KnownSynthetic age门不动。故新scope重复消费到未来Ta必须重新提供fresh source，不能为旧packet扩age；旧delay临时guard显式透传身份但新age0 stale依旧拒绝。

观测trajectory入口扩展（编码前追加，root授权）：原solver::validate_request无条件调用TerminalSyntheticDeckTrajectory::validate，原入口只允许known=true/EXACT_SYNTHETIC_NODES。新估计mean保持known_synthetic=false，唯一新prediction_contract为 `OFFLINE_SIMULATION_JOINT_DERIVED_ESTIMATED_NODES:bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b`。validator只为这个精确false-known合同沿原21node/有限/unit/time/grid/H1数值门开放，并额外要求evaluation_time==source_time exact age0；unknown/mixed true-known+新contract/错proof/非零age拒绝。candidate还必须检查purpose对应knownflag/contract，完整统计来源仍另须guard/proof。它仅证明有限估计mean合法，不证明truth、安全概率或运行资格。原结构/serializer不变，history已逐值比较contract/provenance，跨domain cold与same-request身份不放宽；无需改solver数值实现或模型。其原真实false-known拒绝必须先actual负例，之后新source/跨domain/unknown/age负例及旧默认数值回归。

必要空集lemma与身份floor（实现前追加）：当前proof绑定的四球采用完整product-set稳健解释，不从统计事件推断独立性。固定一个原foot的mean orientation及其他误差为0，deck位置球包含沿单位normal的±rho*n；两成员的gap差为2rho。同一foot原terminal42同时要求gap≥0和gap≤.010m，因此rho>.005m必无鲁棒可行状态/控制；其他误差不能删除这两个成员。rho=.005只是不被本必要条件排除，不能称可行。仅新purpose在terminal实际guard.prepare后、solver前，以kUnreachable/ROBUST_GAP_NECESSARY_SET_EMPTY拒绝，reachability保持未计算/NaN，不伪填球数值；原known sphere筛选、门与20候选输入保持。它是当前球模型的必要空集，不是真实物理机会不存在。

当前唯一proof全coarse和连续position球均≥.05199825531284588m。guard仅为新purpose校验这一已封存min floor，拷贝proof标签但将rho置0/低于floor必须scope拒绝；已验证loader仍须核对完整source/export SHA并忠实映射所有mean/四球，floor和字符串不替代完整loader验证或加密证书。原known-purpose不受此floor影响。先构建没有floor/lemma的当前scope版本，保存实际零球标签伪标FAIL与原真实first-source candidate未被必要条件早拒绝的FAIL，然后加入这两个最小检查并新路径PASS；rho=.005及nextafter边界只用独立数学lemma测试，不伪造统计低球正例。

全源数学映射夹具澄清（2026-10-13，新增实现前）：原导出固定first accepted tick19的x0/previous，在STATIC tick22当前估计节点下实际触发旧initial geometry门，两次原FAIL及partial输出保持。该固定状态并非共同任务实际plant，后续完整固定状态分支逐origin忠实记录validator/general拒绝，不修改输入或声称修复。另新增明确命名estimated_current_mean_math分支，只从每origin当前sealed mean/rotation构造显式离线相对状态：COM=current_p+R_current*(0,0,.202)，body旋转=deck旋转*Rx(pi)，COM速度=current_v+current_omega_N×(.202*normal)，body rate=R_body^T*current_omega_N；previous/control采用原hover thrust及该当前body rate。该状态只为当前anchor数学查询，非GT/未来状态/执行残差，不送共同runner、不推进plant、不作原失败输入替换或控制资格。两分支保留原完整201点/21coarse/20供应端点；一般helper按原absolute严格H谓词实际记录generated 0/19/20及拒绝理由，不加时间epsilon、不挪末端点。独立映射分别核对夹具字段、原39/42及完整源数值，actual共同20仍使用原5m initial。

实际状态（2026-10-13）：唯一derived域已实现并按原source/球/门消费。双全5×601源数学映射及独立原39/42已PASS，域/contract/tamper负例和原相关回归已完成；详细可量化结果与所有FAIL分类见`CONTACT_SIMULATION_JOINT_CONSUMPTION_VALIDATION.md`。该状态只为条件仿真集合消费和有限估计mean合法性；原概率/continuous=false/execution=false不改写，real H=0/runtime=false，完整离线GOAL仍ACTIVE。
