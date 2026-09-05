# 瞬时视觉相对速度设计资格化结果

## 冻结结论

`INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_DESIGN_SUPPORTED`。

唯一runtime候选R0通过预注册design source gate。它直接输出当前图像时刻、local NED轴表示的deck-center相对body-origin速度，利用原瞬时measured-KLT刚体solver和固定相机杆臂；候选恢复函数不接受绝对VO/VLP线速度或GT。

## 固定数据与精度

计划提交 `5a5f9f9`；只读既有 `simulator_gt_velocity_capture_requalification_20260903/combined_s1`，generation commit=`5bc2d893546bc0ad721d69422e3787dadc43885c`。未生成新Bag/SITL，未读取rigid held-out。

| 指标 | 固定design结果 | 冻结门 |
| --- | ---: | ---: |
| Accepted origins / R0 coverage | 982 / 100% | >=99% |
| Relative horizontal velocity RMSE | 0.06396901 m/s | <=0.10 |
| Relative horizontal velocity P95 | 0.13772683 m/s | <=0.20 |
| Worst chronological block RMSE | 0.07118033 m/s | <=0.12 |
| Best lag | 0 s | abs<=0.05 |
| Candidate construction/solve/nonfinite/future-use failure | 0 | 0 |

五个block RMSE分别为 `0.05735/0.06485/0.06575/0.07118/0.05983 m/s`。固定lag `-0.10/-0.05/0/+0.05/+0.10 s` 对应relative RMSE=`0.14114/0.09532/0.06397/0.07219/0.11157 m/s`；主评分始终为原始image sample time，没有按最佳lag移动候选。

这里的coverage分母是前驱冻结的982个accepted instantaneous origins，不是所有raw image或全部任务时间。该结果不证明从启动到终端的完整视觉可用率。

## 参考点、代数与provenance

- native-GT frame与corrected O→B→C reference-point qualification均PASS；relative GT为同一查询时刻的deck-center velocity减corrected body-origin velocity。
- B0/L0绝对甲板速度的前驱RMSE/P95/worst/lag全部回放通过，B0 per-origin max error=0。
- 直接R0与同源 `B0 absolute deck velocity - B0使用的VO body velocity` 的max mismatch=`4.475e-16 m/s`，通过 `1e-12` 门。
- 该恒等式消去的是绝对平移项，不消除姿态/角速度、杆臂、PnP几何、有限帧间光流或处理时延误差。

R0与旧absolute B0是不同被估计量，不能将二者RMSE相减解释成相同任务指标的提升百分比。relative source通过也不意味着绝对甲板速度/加速度的预测门已通过。

## 时钟诊断修正与验证

第一次完整评分发现 `rosbag storage receipt - image simulation time` 给出了约1.788e9 s的无意义“年龄”。两者没有资格化时钟映射，不能相减。已删除该混时钟运算，将image-receipt age明确报告 `NOT_MEASURED`。它从未参与候选、source gate、GT查询或主精度评分。

修正后在相同design Bag上完整复核：除这一诊断字段外，两个JSON的所有source/provenance/统计字段逐项相同。motion sample相对image time的有效年龄P95=`13.9087 ms`，该同域指标保留；它不能替代端到端处理延迟。

测试首先因模块不存在而失败；实现后5项unittest通过，覆盖任意平移消去、旋转和杆臂、无绝对线速度/GT参数、非法/过期输入、共同时间的corrected relative GT、固定lag不修改主评分及gate/classification边界。CMake已注册。全新三个包隔离构建成功，完整colcon test/test-result为 **570 tests, 0 errors, 0 failures, 0 skipped**，diff check通过。

[结构化评分](INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_QUALIFICATION.json) SHA256=`2b9421cf59a6943d61da32cea1fa3465befc6778736e98742bd35438cff571c0`。复现步骤见 [操作指南](../guides/OPERATIONS.md#瞬时视觉相对速度离线资格化)。

## 下一步及能力边界

下一步仅按 [独立采集与资格化计划](../plans/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_CAPTURE_QUALIFICATION.md) 完成干净SITL safe-altitude rigid-body采集和固定R0 held-out评分。当前没有held-out、production shadow、控制周期时间对齐或闭环readiness收益证据。

不修改production、Landing Window或下降参考；dynamic descent/contact、NAV_LAND和自动Disarm继续禁止。最终预测、动态触地、鲁棒性与HIL任务仍未完成。
