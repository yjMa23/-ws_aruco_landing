# 独立 tracking/impact OCP 消融：生成、导数及实际接触前执行

2026-10-12，**INDEPENDENT_TRACKING_IMPACT_ABLATIONS_GENERATED_AND_EXECUTED_WITH_NUMERICAL_FAILURES**。三臂已产生可复现模块数据，控制通过率不全通过，当前离线阶段 GOAL 仍 active。定义见 [理论](../reference/TERMINAL_IMPACT_ABLATION.md)，复现见 [构建说明](../guides/TERMINAL_IMPACT_ABLATION_BUILD.md)。

新专属生成入口仅调用原canonical builder后应用mask；原generator、config、动力学、模型/库/guard、100次上限和门限不改。TRACKING_ONLY去掉terminal J/E/separation成本与24..41 capture约束；IMPACT_CAPTURE_ONLY去掉stage/terminal前12 tracking成本，保留effort/slew、impact成本和完整capture42。FULL为同配置对照。三个独立目录/进程生成和链接，未同进程混载同名符号。

三臂沿原qualified EXACT/PROJECT/cond_ric0/1e−8 stationarity与原curvature guard；实际执行完全复用原FullDuration.run的full39/42、.005s plant、.0025s/解析重放和数值区间门。消融的inner约束不替代full外层门；失败不暴露candidate、不给新命令或直接推进plant。六scene原first request共18次逐字节同冻结full_duration输入；后继状态由本臂真实执行产生。

## 生成与零solve数学资格

三臂均真正生成新的C函数/共享库。每臂18个原六scene样本，126真实generated函数值、252 Jacobian/Hessian检查、324列有限差分通过。generated与masked表达式最大差0；原FD预算最大比值FULL/IMPACT_CAPTURE_ONLY .116174、TRACKING_ONLY .001034≤1，沿原1e−6步长及3e−6+2e−5|fd|，没有搜索或放宽容差。动力学、path39、未关闭通道逐值保持；stage-zero/path/terminal均实测。

先通过preflight才构建/运行该臂solver。首轮遗漏原TERA_PATH，三臂codegen真实EOFError/exit1保留；随后显式复用原固定v0.0.34 renderer与单线程环境，换新目录成功，无下载或依赖修改。

## 原有限任务中的实际结果

| 臂 | 实际.005s小步 | 执行命令 | 五运动完整1s precontact envelope | 新raw2停止 | 原不可行certificate |
|---|---:|---:|---:|---:|---:|
| FULL | 1,000 | 100 | 5 | 0 | 1，零backend/执行 |
| TRACKING_ONLY | 730 | 73 | 1（COMBINED） | 4 | 1，零backend/执行 |
| IMPACT_CAPTURE_ONLY | 90 | 9 | 0 | 5 | 1，零backend/执行 |

TRACKING_ONLY STATIC/TRANSLATION/HEAVE停在原固定T前.65s，ROLLPITCH停在.70s；IMPACT_CAPTURE_ONLY前三运动停在.05s、ROLLPITCH/COMBINED停在.15s。所有九raw2/100迭代请求、actual迭代/缓存残差/初始化/history/模型/结果SHA完整保留，不把raw2称物理不可行，不搜索策略/换输入制造通过。

独立NumPy参考重算全部18段actual原full安全门/控制采用/连续plant/.0025s/解析/39/42/区间/normal/tangent/J/E/separation、失败时刻与停止语义；另核验182个真实raw0的inner成本/约束及2,169候选状态、3,097次实际curvature事件。成本最大差9.71445146547012e−17≤原1e−9；原动态/四元数/KKT/路径/终端门保持。没有将raw2末态晋升命令，所有实际foot gap均正；FULL最小2.717973mm，实际未碰撞/触地。末态指标与完整约束在metrics_actual_stops.csv和各episode样本中，部分方法为最后actual prefix而非T处，不能直接把不同停止时刻的J/E当作触地效果比较。

这是原known-synthetic开发fixture复用，未增加独立heldout或校准样本，不构成真实安全概率。FULL/COMBINED结果仅为接触前包络；actual_touchdown=false，landing_success=null，冲击/反弹/settle与物理收益不可测。

## 计时及回归

| 原reported solve边界 | 请求数（含零backend certificate） | mean ms | P95 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|
| FULL | 101 | 10.311 | 66.739 | 80.551 | 6 |
| TRACKING_ONLY | 78 | 14.300 | 61.993 | 142.910 | 7 |
| IMPACT_CAPTURE_ONLY | 15 | 83.136 | 229.336 | 236.606 | 5 |

该边界包括原solver/guard/diagnostic捕获，沿原1s开发门；certificate早退elapsed字段为原0，不能当实际API耗时证据。六scene完整C++fixture wall分别4.859/5.129/4.923s（包含实际solver、同步导出、plant与内置独立评价，XML记录）；外部独立重放耗时另存命令记录。这是zero compute-time的原离线finite协议，未套用共同任务的50ms采用门，不能将此18个>50ms或任务wall改称实时/WCET通过。

首次每臂1 GTest通过，独立checker已完成数学/actual核对后在CSV末尾误用scene键而触发KeyError，各CTest1/2/exit8全部保留。修正为原scenario键，未改控制输入或物理模型；最终空目录三臂各1 GTest/2 CTest exit0。首轮与最终18段commands/samples/interval/状态/末态逐值bit identity，通过；重复执行不计新独立样本。

证据根build/terminal_impact_ablation_20261012：argv/env/退出码/日志/源码/依赖SHA、preflight、独立JSON/XML、18行完整末态CSV、raw2请求索引、重复物理identity与保护结果。新大raw与首轮失败/最终Release/新生成库在/var/tmp，归档与成员核验见archive_manifest.json/manifest_verification.json。其余共同任务和包回归由主任务统一；本轮没有改solvercore/candidate、冻结baseline、节点、YAML、共享总览/计划/README。

仍需在完整共同信息/执行链下资格化这些消融的数值策略/50ms门，补齐一般窗口、上游估计/校准/执行残差及后续真实接触。保持真实H0/联合EMPTY、SITL/在线接管/动态接触/正式采集/实机禁令；无stage/commit/push。
