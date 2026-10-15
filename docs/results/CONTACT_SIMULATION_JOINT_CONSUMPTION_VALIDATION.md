# 仿真联合连续集合离线消费验收

2026-10-13，RUN：`build/contact_simulation_joint_consumption_20261013`；raw/build：`/dev/shm/contact_simulation_joint_consumption_20261013`。本模块完成合法估计源消费与独立数学映射；完整离线阶段仍为 **GOAL ACTIVE，未ACHIEVED**。没有运行SITL、launch、节点、接触或飞行，没有stage/commit/push。

## 实现与资格边界

新增显式`kOfflineSimulationJoint` purpose、四渠道`kSimulationJointContinuous` scope、canonical exact-odometry domain及constructor expected-proof身份。唯一derived proof为`bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b`；原stats artifact `1410b2...`/qualification `d7b2...`不改写。consumer age exact0、H≤1、whole caps=(2,5,3,1)，原Runtime/unknown/mixed/H0/OOD均拒绝。旧默认KnownSynthetic/空proof与原forward-exact身份保持。

新false-known estimated-node trajectory contract只开放该proof下有限21-node数值输入，仍逐原unit/time/grid/age门验证；known_synthetic始终false，完整来源资格另由guard检查。新域的NED omega→deck按与guard相同方向逐字段精确比较；不加epsilon，旧一ulp异常仍拒绝。

当前proof position球最小`.05199825531284588 m`，guard拒绝携带同SHA但球被置零/低于该floor的标签伪标。loader在C++producer前实际核bundle/原共享七文件/所有export文件SHA，再忠实映射原mean/球。字符串/floor不替代完整loader或变成加密证书。

只有新purpose在terminal实际guard.prepare后、backend前应用必要条件：原同foot gap须同时在[0,.010]，deck position球含沿normal的±rho，gap区间宽2rho；rho>.005必为空。输出kUnreachable/`ROBUST_GAP_NECESSARY_SET_EMPTY`，不伪填reachability或solver结果，不删原20供应端点，不放任何物理、raw/KKT、39/42或时间门。rho=.005只是未被这一必要条件排除，不能称可行。该结论仅针对当前球模型。

## 先失败、再通过

- 原pre-scope版本2个actual负例FAIL保留：旧scope拒绝；真实first-source全部21coarse存在R*Rᵀomega舍入差，最大2.08e-17。旧false-known trajectory拒绝的1个FAIL也保留。
- 没有floor/必要空集的before_gate版本9用例为7PASS/2FAIL：零position球可误带proof标签；原真实全球请求进入backend后coverage失败。修复后新空after_gate版本9/9PASS，后续related15中的同9用例再次PASS。
- 新低层nominal mean真实调用solver、没有controller/witness/command/plant。原9用例工作流77/89ms含JSON序列化，纯solver API分别21.424/33.163ms、backend21.179/32.338ms。两次>50ms工作流诊断FAIL保留，不能把77/89ms称solver耗时，也不提供完整控制周期50ms资格。后related重复的solver API36.591ms仍仅低层诊断。
- 最初固定tick19 x0/previous全源导出在STATIC tick22实际触发原initial hard path门，两次FAIL和partial输出保留。没有以新夹具替换它。
- 初次未重新configure就build新export target的“no rule”exit2保留；之后新日志configure/build通过。before_gate事后copy包含parent新prepared_request修改的问题，错误副本和原manifest保留，另以实际编译前snapshot校正两个window文件及17个已执行source/object身份，不把事后代码称旧编译源。

## 完整源与独立映射

两个明确分支分别完整消费同一固定5测试episode，每个601origin。固定状态分支保留first actual状态；`estimated_current_mean_math`分支只从该origin当前sealed mean/rotation和预登记.202m相对偏移构造离线数学查询。后者不进入共同任务，不读GT或未来实际状态，不推进plant，不作原失败输入修复或控制成功。

| 项目 | fixed_first_state | estimated_current_mean_math |
| --- | ---: | ---: |
| 原origin / accepted / H0 | 3005 / 2005 / 1000 | 3005 / 2005 / 1000 |
| 原201点转换 | 403005 | 403005 |
| 全20供应端点 | 60100 | 60100 |
| 原accepted必要空集端点 | 40100 | 40100 |
| 原当前anchor39/42独立逐项行 | 2005 | 2005 |
| 原initial hard path拒绝 | 1492 | 0 |
| 严格实际生成端点数分布 | 508×20、5×19、1492×0 | 1989×20、16×19 |
| frame/ball最大独立差 | 0 | 0 |
| 原39/42最大独立差 | 4.55e-13 | 8.88e-15 |
| 夹具字段最大独立差 | 0 | 1.11e-16 |

原strict absolute H谓词的19端点结果保持，不加tolerance或移动T。403005中397898个旧forward roundtrip不逐bit相等；新inverse方向全部逐字段同源。独立Python不调用新C++helper，复用先前合格NumPy原39/42公式，核所有源标签/时间/四球/转换、夹具、生成端点和rho=.005前后exact-Fraction边界。

原only-export身份核验的两分支PASS按其原范围保留；补强版重新在producer前核原995共享七文件（含5.6GB predictions，固定5就在同文件）、bundle及export SHA，未重复统计校准或替换源。

## 相关回归与可复现封存

- 新scope/current tree纯C++安全包：33审计目标，571独立GTest，0error/failure/disabled/skipped；604 colcon计数=571用例+33CTest wrapper。新空build/install/log/XML，build58.2s/test1.76s/test-result均exit0。排除Python业务、launch/integration、节点执行与飞行；唯一warning为原unused geometry_proximity_candidate。
- general/window/owner/guard/coverage/rollout/candidate及原独立reference：15/15CTest PASS（19.36s）。该普通回归曾与非计时数学导出并行，不能称隔离50ms资格采样。
- 原delay实际+独立：2/2 PASS（2.55s）；原终端preflight6及同固定roll/heave重放通过，随后原完整terminal22/22 PASS（32.39s）。旧native理想double FAIL及原3FAIL/2NotRun原封存保留，没有迁移或删除。

每次精确command/config/environment/exit/log SHA、XML、source/dependency/binary/object/data/proof身份保存在RUN。原terminal preflight/full协议共用部分GTest XML位置，最新完整suite XML封存，preflight独立JUnit与stdout另保留；没有失败被覆盖。HEAD/index核对及全部源快照/归档成员逐SHA验收见RUN manifest/seal文件。前一安全包571资格只归pre-scope snapshot，本轮有独立新包记录。

原stats仍continuous_time_qualified=false、execution_residual_qualified=false；新derived proof是带canonical/exact-odometry假设的条件集合传播。real H=0、Runtime=false，消费映射和接触前终端结果均不称着陆成功。主共同20实际消费及全阶段集成由parent分别封存，本模块不替其宣布完成。

持久全raw归档为`/var/tmp/contact_simulation_joint_consumption_20261013_raw_evidence.tar.xz`，161,170,628B，SHA `93638d518db2e258f15cf641cb2103b0ecac8c47e6e7ce4007e8cbde34fe6db6`；6,233路径中604内容同字节采用标准tar hardlink去重，所有原路径/FAIL字节保留。完整流式逐SHA通过，随后在新`/var/tmp/contact_simulation_joint_consumption_20261013_restore_verify`真实逐文件write/fsync/独立read-SHA（6233路径、604实际同inode硬链接、76 symlink target）通过，40.05s，验证副本已回收。只有完成持久+真实恢复验收后，parent明确授权回收本轮raw RAM cache；cleanup ledger/命令/退出码/log均记录，历史其他目录及原archive不动。first actual摘录另持久保存至RUN/first_actual_dense.csv。原随机访问压缩包验证器因硬链接反向反复解压主动SIGINT（exit-2）日志保留，改用单遍流式验证，不是模型FAIL被重分类。
