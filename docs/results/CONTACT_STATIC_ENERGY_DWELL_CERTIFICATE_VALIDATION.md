# 静态连续能量驻留证书验证

2026-10-16最新离线：同一静态实际轨迹的末段约101ms已取得连续ODE条件证书，精确有理数独立核验通过；旧失败策略保持拒绝。证书依赖原模型和给定初值误差球，未证明观测误差或全5m执行误差；原3次完整记录超时与完整观测链仍待完成，GOAL ACTIVE。

本模块完成原静态后段的条件连续ODE充分证明。未证明初值误差假设对完整5m/实际观测成立，不报告完整物理着陆成功；landing_success=null，GOAL ACTIVE。

## 原输入与结论

父索引SHA：6f39f48eefeaff4d3617eedb9dba9ed307900d7649ce82008bb8c733f0d2e875。固定最后101原宏步，begin=1015.449、end=1015.55，不按quiet选段，不延长原Tc+1或改变原.1N/100ms/39/42/quiet。原实际首触历史true、STATIC共面矩形/对角惯量、实际零rate保持、原模型和所有命令包络均明确验证。状态/时间预算分别±2e−9（每个有单位的分量）、±1e−10s，保证时间长度另减两端预算。

用原接触势能局部凸性和能量耗散证明全区间，未定义新的数值插值。C++双精度向外区间仅候选；独立Fraction精确有理数及Decimal80 sqrt后精确平方检查核全部界/门。原数字/原误差球/所有FAIL不覆盖。

| 连续量 | 保守界 | 原条件 |
|---|---:|---|
| 保证时长 / s | 0.1009999998 | ≥.100（精确十进制） |
| 初值能量上界 / J | 7.39282613755e-10 | 进入辅助域 |
| 连续能量上界 / J | 1.40794650016e-09 | <辅助cap |
| 事前公式cap下界 / J | 1.52162059447e-09 | 非调参接受门 |
| 单足Fn下界 / N | 0.00966662845933 | >0支持原接触模式 |
| 总Fn下界 / N | 0.0779062902022 | ≥.02 |
| 各足gap绝对上界 / m | 8.87364022836e-06 | ≤.002 |
| 各足完整速度范数上界 / m/s | 0.000138251732207 | 法向≤.010、切向≤.020 |
| 姿态角上界 / rad | 4.87317270806e-05 | ≤.10 |
| 实际角速度范数上界 / rad/s | 0.000335612455092 | ≤.20 |

两个normal最终case通过；原frequency8、fixed9.09、geometric、错误空前缀全为ENERGY_BOOTSTRAP_NOT_CLOSED，原partial_boundary_FAIL为INCOMPLETE_ORIGINAL_END。它们仍是原FAIL，不用新局部证明改写原捕获/物理任务状态。

## 假设的实际含义

±2e−9来自数值独立重放比较预算，本证书将其显式作为局部初值球假设；它不是已校准传感器误差或已证明的完整5m ODE误差。原观测联合球大于5mm的空捕获集保持，没有缩球、扩gap、减noise或把源转标为known deterministic。只证明原静态ODE从该球在原命令包络下的有限条件命题。观测/执行初值资格、模型失配/动态、未见controller/非对齐/完整上游/公平contact矩阵与全离线目标均未完成。

## 实际执行、独立复核与回归

原七case各727完整成员逐SHA核验，108599原成功步/2172 ADOPT身份复核；两个正case各101原数值点及原初值quiet/能量/力/速度/姿态均处于同一连续包络。没有新增controller重跑或冒称本轮重新积分全部108599步。原完整13D独立重积分按父数据及RHS/读者源码SHA同一复用。

两空目录各7 GTest（含两个冻结正例、旧拒绝、非法/模型/coverage/时长/几何/未首触/rounding反例）通过；10小输入文件按base+delta封存后完整实际同时写入/fsync/重读，独立7情景/6破坏输入和精确零开方通过。首触history缺省guard的早期接口源码/binary/结果保存，原正输入标志已true；补guard后所有原7证书字节同一。精确零sqrt直接返回零防止Decimal.next_plus(0)产生巨型分母，其旧代码也保存。首次测试漏cmath的构建FAIL留证。

独立后7新GTest、原两套各30 C+++14 Python相关回归通过；原15550行clock和golden字节同父。复用父已隔离三包前缀实际colcon build/test/test-result：791 tests/0错误/失败/跳过；这是包回归，不是新空目录package构建。新证书模块另有两空目录独立构建。

## 全部离线证书耗时

下面仅离线纯评价及JSON/stdout记录成本，单位ms；不含上游/controller/plant，CSV自身在采样之后写。不能替代原完整周期时限。原STATIC/FULL旧默认cycles240/261/272的3个plant+记录FAIL/max210.708249ms保持；与较早IMPACT A-PRED COMBINED 54.448765ms记录分别留证。

| 执行/口径 | 样本 | mean | P95 | P99 | max |
|---|---:|---:|---:|---:|---:|
| primary_history_guard_tests / certificate_s | 7 | 0.009964 | 0.018574 | 0.020372 | 0.020821 |
| primary_history_guard_tests / through_output_s | 7 | 0.080875 | 0.123135 | 0.127615 | 0.128735 |
| reproduced_history_guard_tests / certificate_s | 7 | 0.010667 | 0.019993 | 0.021601 | 0.022003 |
| reproduced_history_guard_tests / through_output_s | 7 | 0.088376 | 0.132593 | 0.133954 | 0.134294 |
| post_independent_tests / certificate_s | 7 | 0.011344 | 0.022586 | 0.024572 | 0.025069 |
| post_independent_tests / through_output_s | 7 | 0.084998 | 0.135097 | 0.142666 | 0.144558 |

## 证据与后续

EVIDENCE_INDEX包含源码、.o.d依赖、两实际ELF、配置/命令/退出码/未截断50区间、精确有理数端点、输入/data身份、所有旧新FAIL、恢复凭证及全部SHA。原两份小证明包及新metadata均持久封存/实际恢复；父141档案保持。原生产核心/common/sole staged计划逐SHA保持，无stage/commit/push。

图为原数字点与连续界，未插值实际状态：

![静态连续能量证书](../../build/contact_static_energy_dwell_20261016/static_energy_dwell_certificate.png)

下一步：全5m执行/观测误差与失配资格，原3完整时限FAIL根因，观测→一般不确定性窗口/四态/owner/NMPC→接触闭合，新独立controller、非对齐/含上游完整周期和共同五运动/三成本/冻结基线contact矩阵。所有运行禁令/GT边界保持。GOAL ACTIVE。
