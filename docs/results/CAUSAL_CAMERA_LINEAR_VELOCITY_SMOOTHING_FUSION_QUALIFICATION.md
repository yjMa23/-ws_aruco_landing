# 因果相机线速度平滑与融合资格化结果

## 冻结结论

`CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_NOT_SUPPORTED`，selected_candidate=null。

预注册 M3/M5/M9/F0 均未通过 source RMSE<=0.08 m/s 门。全部候选 coverage=100%、future-use=0、construction/nonfinite failure=0；按计划，四个候选的下游均为 `NOT_RUN_SOURCE_GATE`，没有运行候选 deck solver，也没有读取 rigid held-out。

## 数据与回放

计划提交 `34cd261`。只读既有 `simulator_gt_velocity_capture_requalification_20260903/combined_s1`；generation commit 为 `5bc2d893546bc0ad721d69422e3787dadc43885c`，未生成新 Bag/SITL。982/982 origins，missing image receipt/GT=0，corrected native-GT frame/reference-point 与 H0/L0 replay全部 PASS，H0 reconstructed camera velocity max error=0。

H0 deck RMSE/P95/worst-block 为 `0.10571511/0.20997900/0.12400357 m/s`，lag=-0.05 s；L0 corrected physical linear positive control为 `0.06315513/0.13490268/0.07018616 m/s`，lag=0，全部 absolute gate PASS。

## Source 评分

| 候选 | Coverage | RMSE (m/s) | P95 (m/s) | 平均输入年龄 (ms) | Source gate |
| --- | ---: | ---: | ---: | ---: | --- |
| H0 | 100.0% | 0.08300234 | 0.12899371 | 5.624 | FAIL |
| M3 | 100.0% | 0.08317038 | 0.12707623 | 15.246 | FAIL |
| M5 | 100.0% | 0.08505231 | 0.12865544 | 25.161 | FAIL |
| M9 | 100.0% | 0.09359348 | 0.14497067 | 45.109 | FAIL |
| F0 | 100.0% | 0.08293797 | 0.12776851 | 8.036 | FAIL |
| VLP0 | 100.0% | 0.08319240 | 0.12712780 | 10.449 | FAIL |

M3/M5/M9 的 source RMSE 均比 H0 差；延长均值历史不能关闭源误差。F0 仅改善 `0.00006437 m/s`，不足以跨越冻结门。均值历史年龄如实报告，输出仍对应当前图像采样时刻，未通过移动评分时间戳隐藏滞后。

## 同源误差与源码证据

982 个共同有效 origin 的 VO/VLP 两轴误差 Pearson 为 `0.990872/0.993134`，两源差值的 horizontal RMS=`0.01029074 m/s`。VO mean bias=`[0.00974073,-0.00964240] m/s`，VLP=`[0.00981434,-0.00912648] m/s`。

由本轮已报告均值与 RMSE 可知，VO 常值均值项只占总误差平方均值的 `2.73%`；这不是一个已资格化的偏置修正器，也不授权从 GT 学习偏置。当前数据不支持继续搜索均值窗口或同源融合权重。

当前外部 PX4 commit `2ba5840a19ab00f92ce66ee5c09060745d3c6725` 的 `src/modules/ekf2/EKF2.cpp` 中，`PublishLocalPosition` 与 `PublishOdometry` 均从 `_ekf.getVelocity()` 发布速度；`EKF/estimator_interface.h` 再转发到同一个 output predictor。源码与本轮高相关性一致，VO/VLP不能作为独立传感器解释。源码审计未修改 PX4。

## 验证与复现

新增 unittest 首次运行因模块不存在而失败；实现后 8 项检查通过，涵盖均值/变化速度、真实输入年龄、release/reset/历史跨度、VLP过期、非有限值、相机杆臂、零方差相关、source先行门与全局tie选择。CMake已注册该测试。

三个包全新隔离 build/install 构建成功；完整 `colcon test` / `test-result --verbose` 为 **569 tests, 0 errors, 0 failures, 0 skipped**。`git diff --check`通过。

复现命令见 [操作指南](../guides/OPERATIONS.md#因果相机线速度平滑与融合离线资格化)。[结构化评分](CAUSAL_CAMERA_LINEAR_VELOCITY_SMOOTHING_FUSION_QUALIFICATION.json) SHA256=`0eb0cf1fb25394fccba6d4dd9c1d888ae2bb0a0c2151f8b94ebea2c4a2944a6a`。

## 后续边界

关闭本轮固定均值/等权融合族，不扩展窗口、权重或seed。后续应先检查控制真正需要的相对速度是否必须经过绝对相机线速度：既有 instantaneous flow 的相机平移项与同源 UAV 速度相减在代数上可消去，但尚未证明这一相对量的数值精度、独立数据性能或闭环收益。必须独立 theory/build/qualification plan 后再评分，不能将该代数性质宣称为 readiness 已通过。

GT仅用于离线评分，production、下降/contact、NAV_LAND、自动Disarm均未修改。
