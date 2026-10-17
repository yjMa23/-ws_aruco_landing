# 同滤波历史截距单因素对照验证

2026-10-16最新离线：相同KF位置历史、仅改截距的单因素对照完成两套3005开发帧/完整恢复独立重算，原v/a/姿态保持，但50ms/1s位置max32.016/243.852mm均劣于原28.056/239.576mm，按事前门拒绝。原模型/球/控制/全部FAIL保持，候选H0，GOAL ACTIVE。

父索引 e327a49c7fd939ddd07fe55f0c8a63c7b7d0e57f0e4f53897235abdfed405c1f；同五controller-development源proof c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5。原始输入/噪声/接纳/窗口/物理/39/42/统计球/失败门不改。

| 固定全五源supported位置max | 原模型 / mm | 仅截距候选 / mm |
|---|---:|---:|
| τ=.05s | 28.055634771 | 32.015961393 |
| τ=1s | 239.575767794 | 243.852394013 |

两项均变差，accuracy gate exit1/DEVELOPMENT_CANDIDATE_REJECTED。原raw-fit拒绝与全部旧FAIL保持；新候选H0/NOT_CALIBRATED，没有启动cal/test或接入控制，不报告着陆成功。

新helper从原已滤波KF位置按相同接纳时刻求同1.5s/至少6样本QR，核其v/a与原输出等价，再仅给原位置加截距差；所有原v/a/q/w/alpha严格复制。没有输入去滤波或导数再计算的混杂。缺测不添加样本、重初始化清历史、原clock失败先于本历史更新；原无效预测无候选。

两空目录各6 GTest/完整3005帧，base全均值float同原、两套candidate CSV逐字节相同；6输入+两6输出完整literal封存并实际fsync/重读/全部同时恢复。独立NumPy重新建KF历史/QR/shift并核57545行位置，max差6.217249e−15；全部未改列和支持/invalid保持。全部21时域×五运动的四通道逐点误差、mean/RMSE/P95/P99/max及全部时长保存，开发误差不是安全概率。

首两build exit2为同源码行多个GTest异常宏产生重复标签；原错误源码/日志保留，拆行后分别fixed构建通过，模型/门未改。两套原stream3+projection1+estimator11、独立后5新数学/clock与父隔离三包791通过。prefix复用，不声称新空目录package。

逐帧时间含原stream估计/包处理和新fit；through_output含候选/trace同步记录，最后时间标量/换行在采样后。loader在帧边界之外、binary过程时间覆盖，未计作实际controller或完整像素/非对齐上游资格。原控制器、统计球/52mm floor、旧Tc和全部数值/物理/超时FAIL保持。

![五运动21时域最大位置误差](../../build/contact_filtered_intercept_ablation_20261016/filtered_intercept_development.png)

所有命令/配置/环境/退出码/日志/源/依赖/实际ELF/数据/实际恢复/SHA与独立索引复核见同名EVIDENCE_INDEX。完整观测控制链、执行/观测误差/失配、未见/非对齐/上游和公平contact仍待完成，GOAL ACTIVE。

封存辅助脚本首次将父索引路径误指向尚未生成的自身索引，读取前即exit1；原脚本/日志保留，修正为冻结父e327a49c…后以新命令封存，不改任何输入、模型或门。
