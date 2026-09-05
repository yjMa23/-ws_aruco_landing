# 视觉相对 twist C++ 数学核心与分工等价性

冻结结论：`VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY_PASS`。

## 范围与实现

按理论/构建计划提交 `ffcbf12`，在 detector 已有 core 库新增 ROS-free 六维视觉相对 twist 求解器。先写合成运动与非法输入测试，首次编译因接口不存在失败；实现后通过。使用已有 OpenCV SVD，不新增运行期库；测试探针复用原离线资格化模块，所需系统 Python 测试依赖补入 package.xml。

输入仅为当前相机系米制点、deck-center、前后归一化像点和图像间隔。核心不接收 PX4、GNSS、绝对线速度或 GT。相机旋转系解 `(w,gamma)` 经 `u=w+omega_camera×t` 和原机体杆臂补偿恢复 R0；原 PnP/KLT、原资格化器和阈值没有修改。

8-track、有限性、正深度、dt（含原1e-12 s舍入容差）、rank=6、列归一化condition<=1e3门均保留。无效返回空。调用者仍需保证至少两个marker；本轮没有移植完整KLT前端或修改生产回调。

## 验证

GTest覆盖平移/旋转/混合运动、非零相机中心与机体杆臂、dt边界及容差、少track、退化几何、高条件数、NaN/Inf和非正深度。标准流探针检查畸形、截断、超长和空输入。

设计数据先通过原manifest/source/provenance及精度回放，再对原982个origin运行C++；通过后才按同一probe/evaluator哈希读取prospective rigid数据。旧reserved held-out未读取。此处对已经评分的独立数据执行实现等价性检查，不再将其作为新的盲测。

隔离构建三个包成功，**575 tests, 0 errors, 0 failures, 0 skipped**。构建仅有既存 terminal_contact_stabilization 未使用参数和第三方VRX warning，本次核心无warning。构建/测试完整命令见[操作指南](../guides/OPERATIONS.md#视觉相对-twist-c-核心等价性)。

## 固定数据结果

| 指标 | Combined design | Prospective rigid |
| --- | ---: | ---: |
| 原始origin / C++有效数 | 982/982 | 994/994 |
| C++对Python水平差异P95 (m/s) | 3.9023e-15 | 4.0030e-15 |
| C++对Python水平差异max (m/s) | 8.5330e-15 | 1.0618e-14 |
| 相对速度RMSE (m/s) | 0.06396901 | 0.06894143 |
| 相对速度P95 (m/s) | 0.13772683 | 0.14736106 |
| 最差block RMSE (m/s) | 0.07118033 | 0.07980262 |
| best lag (s) | 0 | 0 |
| C++失败数 | 0 | 0 |

两份数据都满足差异P95<=1e-6、max<=1e-5 m/s、availability>=99%及原source精度门。zero-gyro线速度差异max分别4.3051e-14/3.9850e-14 m/s，角速度补偿差异max分别5.4283e-14/5.7797e-14 rad/s。设计缺失、失败或probe哈希不一致的三个额外负向检查均在读取held-out前拒绝。

完整结果：[design JSON](VISUAL_RELATIVE_TWIST_CPP_DESIGN_PARITY.json)、[rigid JSON](VISUAL_RELATIVE_TWIST_CPP_HELDOUT_PARITY.json)。

## 证据与边界

运行产物与日志位于被Git忽略的 `results/visual_relative_twist_cpp_parity_20260906/`，包括实际probe、原始JSON及构建/测试日志。结果JSON记录manifest、probe、evaluator、导出输入和design前置结果的SHA256；原始数据及归档见[独立数据资格化](INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_QUALIFICATION.md)。

本轮只验证数学核心和视觉/机体补偿分工，不证明完整图像pipeline的实时覆盖率、端到端延迟或控制收益。没有新增ROS数据流、运行参数、SITL采集或控制权限。下一步为真实callback时序和默认关闭的在线shadow制定完整理论/接口/构建及分级验收计划，随后才实现；连续readiness、动态下降/contact、NAV_LAND和自动Disarm仍未解锁。
