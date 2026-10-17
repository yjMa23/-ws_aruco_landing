# 原始位姿一致平移拟合开发验证

2026-10-16最新离线：原始位姿一致p/v/a拟合候选完成两空目录/3005原开发帧重放及恢复后独立重算，但50ms/1s最大位置误差均变差，按事前门拒绝。原模型/统计球/控制与全部FAIL保持；新候选H0，未进入cal/test或控制。GOAL ACTIVE。

固定父索引：c0203295c6cf2c4358412a591115a092c4e973a88e60ece87af770738f7ac699。原输入proof c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5，只使用原五controller-development source；未用旧/新cal/test样本做候选选择。

| 事前全五源supported位置max | 原模型 / mm | raw一致拟合 / mm |
|---|---:|---:|
| τ=.05s | 28.055634771 | 31.465872603 |
| τ=1s | 239.575767794 | 258.438705882 |

两项均变差，accuracy gate exit1，候选拒绝。原模型与全部旧结果保持；无重新挑场景、缩球或放宽门。新方法结构上的p/v/a一致性未满足性能门，不能接入原统计proof或控制。新模型H0/NOT_CALIBRATED、landing_success=null、GOAL ACTIVE。

原接纳门/1.5s窗口/6样本、原异常/失效/重初始化规则及原q/w/alpha保持。两空目录各6 GTest，完整3005帧57545行，base字节同原、candidate两套字节同一。6输入+两份各7文件literal封存并逐成员实际写出/fsync/重读，再全部同时恢复后独立NumPy从raw重建；全部平移行max差1.260104e−13，姿态/角速度/支持与invalid保持。全部运动/21时域/四通道逐点误差与mean/RMSE/P95/P99/max及两份计时均保存。

原stream3/投影1/估计器11两套相关回归和独立后5数学通过；初始误用DeckMotionEstimator.*选择0项被计数门拒绝，原exit1/XML保留，正确套件DeckMotionEstimatorTest.*补齐，未重跑候选找低误差。父隔离三包791 tests通过，复用prefix而非新空目录package。

拟合时间含原update/predict/packet构造和新fit；through_output含同步两个CSV/trace输出但自身最后成本标量/换行在采样之后。source全量装载不在逐帧边界，包含在binary过程总时间。无实际controller、像素/FoV、非对齐或完整上游实时资格；旧捕获/物理/历史超时FAIL保持。

![全部五源21时域开发最大误差](../../build/contact_coherent_translation_fit_20261016/coherent_translation_development.png)

构建/命令/配置/环境/退出码/日志/源/依赖/ELF/所有数据SHA、完整恢复及独立复核见同名EVIDENCE_INDEX。下一开发对照须继续先冻结理论/验收，不将开发误差叫安全概率。
