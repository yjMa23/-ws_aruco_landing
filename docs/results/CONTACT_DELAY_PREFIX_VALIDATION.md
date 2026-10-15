# 单周期终端延迟前缀与同source未来候选验证

2026-10-12，状态 **CONTACT_DELAY_PREFIX_NUMERICAL_CANDIDATES_VERIFIED**。证据根build/contact_delay_prefix_20261012；先冻结[理论](../reference/CONTACT_DELAY_PREFIX.md)及[构建§25](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，没有stage/commit/push、ROS node、SITL或PX4启动。本轮写入/测试没有审批请求，完整文件权限已生效。

## 实现与验收

新ROS-free prepare_contact_delay_prefix复用原rollout/coverage，用当前估计与已采用previous控制数值预测原wire 50ms前缀，连续传播原误差球；path不合格不生成未来输入。source在Tc与Ta分别验证，原solver source age 0.05s保持，不能把Tc新鲜当作Ta新鲜。结果没有command/plant/history。新的initial_node_index默认0，仅显式1支持当前单周期域；实际solver/binder/reservation/snapshot按同一原节点后缀读取，原21coarse/201dense/source/T均不改，JSON记录非零起点，冻结binary不编码/不创建假输出。默认GN/guard OFF/策略false和冻结baseline保持。

空目录release新10/10 GTest、2/2 CTest、全部命令exit0。独立55前缀含50开发输入/五原scene，550 RK4/解析ZOH步、550个90位Decimal严格球检查、5,500 held joint扰动端点通过；最大均值及解析差均1.110223e−16≤原1e−10，最大outward球算术slack8.239482e−20。逐值核对原21节点/201source及metadata；N1..19选择、N0/超长/非法起点、选中节点几何、23组采用/源/时间异常、大球不可行、50组增球单调、warm/cold/reset/失败清history和binary拒绝无输出全部通过。独立回算实际候选动态/path/terminal与每attempt提交的54维参数，沿用原1e−8/1e−7门；未来witness不能被Tc context消费。

## 五原场景实际求解

全部仍用原初始scene source及固定T1001.0，Ta1000.05，N19/190个后缀coverage cells。前缀预测不使用actual未来状态，候选全为prospective；没有控制采用、plant推进或真实触地。

| 场景 | 后缀path39最小 | terminal42最小 | prefix+binder完整wall ms |
|---|---:|---:|---:|
| STATIC | 0.0197970005 | 0.0212946019 | 34.354 |
| TRANSLATION | 0.0197970005 | 0.0212946019 | 30.779 |
| HEAVE | 0.0197946998 | 0.0212922698 | 27.996 |
| ROLLPITCH | 0.0126718766 | 0.0141663384 | 27.846 |
| COMBINED | 0.0149449172 | 0.0164371384 | 27.100 |

五次完整新API包含前缀及全部binder/refinement，mean29.615ms/P95=33.639ms/max34.354ms，50ms miss0；同期存在独立编译/测试，记录不作为实时隔离试验或WCET。首轮开发9测试/2CTest通过，增加已支持N1..19时间域检查后从空目录完成最终10/2；两轮原输入/门/失败均保留，重复数学用例不算独立任务或着陆成功样本。commands=plant_advances=0，actual_touchdown=false、landing_success=null、full_delayed_task_verified=false。

## 回归与保留失败

原zero-delay五场景新8/8及独立2/2通过，每场景原完整1.95s/18重采用terminal，五组trajectory.jsonl/native.csv与上一轮封存raw字节相同。原reservation19/2、window12/200、NMPC22/preflight6/固定ROLL和冻结HEAVE均通过。包级隔离symlink/compile_commands构建、经审计纯C++测试和test-result均exit0，571/33 targets、raw604、0 errors/failures/skips；未运行Python/launch/飞行入口，原unused-parameter warning保留。

完整旧profile16 PASS/2 FAIL/1 NotRun、exit8：原名义连续恢复仍无accepted recommit，native double仍23条超原5e−5（最大0.000231411533），依赖Python未运行。原TRANSLATION26 cold raw2、baseline reset/fresh、A-CP及所有历史deadline失败保留。本轮原window max48.761ms/0错期，protocol max52.458ms/1错期；完整实时资格未通过，不能用五个新API小样本覆盖历史失败。

首次构建入口选择不当造成两次配置失败：readiness venv缺PyYAML，继承native生成时PX4_SOURCE未提供；源/命令/退出1保存，最终最小入口直接复用终端库及已有system Python。隔离回归脚本首轮迁移/tmp漏改exe路径，Popen FileNotFound、child未启动，非NMPC失败；启动失败原日志/脚本与退出保存，正确已构建路径实际运行原全部门通过。没有补假命令或篡改旧失败输入。

## 证据与剩余

保存命令、环境、退出/log SHA、原source/未来request/result、每个前缀端点/球、独立reference、XML与配置。raw_evidence.tar.gz及archive_manifest保存/tmp raw证据，final_source/compiled dependency/external artifact/保护清单保存源码与产物身份；初始dirty/历史regular文件/linktext/index/HEAD/PX4只读状态及原库/冻结ROLL/HEAVE不变，旧安装头symlink目标随授权当前头变化，原字节有快照。不能将旧live header目标称immutable源码。

下一步把已验证前缀接入pending dispatch与独立采用receipt，保持当前Tc和Ta事件分离，验证超时/缺失/异常receipt撤销、首命令连续性、tail hold及完整带延迟五场景物理时段，再到多机会连续恢复、公平冻结baseline与必要消融。任意非对齐/多周期延迟及真实执行lag未实现。真实联合预测/执行资格EMPTY、真实H0、PX4/接触/反弹/settle、formal总误差/校准概率与50ms WCET未验收，既有禁令保持，GOAL未完成。
