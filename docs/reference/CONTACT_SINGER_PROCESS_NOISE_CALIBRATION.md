# 选定 Singer 过程噪声模型的前瞻联合校准

## 目标与边界

本模块仅为开发集选出的平移 Singer 模型 `T=0.25 s, g=0.005 m/s^(5/2)` 建立新的有限仿真校准集与独立测试集。它不修改生产估计器、窗口、NMPC、owner 或 plant，也不读取旧 held-out 结果来选择模型或阈值。Ground Truth 仅进入离线传感器仿真和独立误差评价。校准/测试结果只描述固定 canonical 场景和有限 episode 的经验覆盖，不代表真实安全概率。

开发候选及筛选规则已冻结在[过程噪声筛选合同](CONTACT_SINGER_PROCESS_NOISE_SELECTION.md)：唯一选中 `g=0.005`，不再比较候选。新的 Producer 必须只读图像采样时刻对齐观测与原机体位置；不得接收 GT、scene/profile 参数、未来样本、校准分数或控制/plant 状态。原姿态、角速度/角加速度流、观测接纳/重置/失效门、噪声、初始状态、`T` 和滤波更新顺序保持不变；只将单轴 Singer 过程噪声强度固定为 `q=g²`。

## 输入、输出与事件

校准与测试各使用原五个 canonical motion profile、20 Hz、30 s、601 ticks、原噪声与失效模式。冻结前只允许以development角色、原五个既有seed各一次运行生成器，用来与已冻结观测逐字节核对；不得由该检查生成calibration/test数据。传感器生成器使用 Ground Truth 仅生成带噪相对位姿；预测器只消费生成后的 observation CSV。每个 episode 输出完整观测、估计状态、接受/支持/age、21 个 50 ms 锚点、由 Singer 状态转移精确计算的 201 个 5 ms 平移均值、同一冻结 SO(3) 流的姿态/角运动、全部 supported/unsupported 误差、逐阶段时延、命令/配置/环境/退出码和 SHA。

每个有效起点的支持规则固定为：原估计状态为 `UPDATED`、观测 age `<=1e-9 s`、原接纳计数 `>=20`；missing 帧不清零接纳计数。每个 episode 至少 50% 的 601 个起点必须受支持。误差四通道固定为位置欧氏误差（m）、速度欧氏误差（m/s）、姿态测地角误差（rad）和角速度欧氏误差（rad/s）。

有限联合事件是同一 episode 所有受支持起点、全部 201 个时间格（`tau=0,0.005,...,1.0 s`）及四通道误差同时落在校准界内。201 点由 21 个因果锚用冻结 Singer `F(Δt)` 和 SO(3) 流产生，不做线性插值，不引入未来观测。这里验证的是 5 ms 有限格；未证明相邻格之间的连续时间误差界，不能仅凭本模块打开一般接触窗口。

## 统计冻结

全新 seed 命名空间为：calibration `1,510,000,000 + scene_index*100,000 + replica`（每 scene 99 个，replica 1–99）；test `1,610,000,000 + scene_index*100,000 + replica`（每 scene 100 个，replica 1–100）。未见 controller namespace `1,710,000,000 + scene_index*100,000 + replica`（每 scene 20 个）仅保留，本模块不得生成。旧 development、旧 calibration/test 与旧保留 controller namespace 分别为 1.10b、1.21b、1.31b、1.41b，均不复用。运行前逐一核对实际 episode seed 清单无交集。

每 scene 的 `development_scale[201,4]` 仅从冻结 `g=0.005` development episode 的受支持误差按格点取最大值；所有尺度必须有限且严格为正。episode 分数为所有受支持起点、201 格和四通道的最大 `error/scale`。每 scene 99 个校准分数取 rank 99（最大值）作为乘数；scene bounds 为乘数乘以本 scene development scales；全局 bounds 是五 scene bounds 的逐坐标最大值。校准必须完成 495 个 episode 并独立复算后，冻结并实际恢复核验 artifact 字节/SHA，之后才可生成第一条 test 观测。

每 scene 100 个独立 test episode 都须通过 episode 支持门，且至少 95/100 episode 的所有支持点/格/通道同时位于冻结全局 bounds 内。任何失效、覆盖不足或数据身份错误均保留并按预注册规则分类；不得换 seed、重拟合 bounds、改支持门或回看 test 调参。test 运行前后 artifact SHA 必须相同。该 99 阶和 95/100 门只形成固定模拟分布上的经验结果；可交换性是假设，不是实船概率或安全保证。

在独立 test 通过前后，模型 `H=0 / NOT_CALIBRATED`，不生成控制输出或 plant 步进。即使统计门通过，旧 49.232 mm 联合球不转移到新模型；连续时间可信域、一般窗口、完整控制任务与物理接触仍须分别资格化。
