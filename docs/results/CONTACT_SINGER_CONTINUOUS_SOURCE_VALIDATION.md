# Singer 连续源与接触窗口适配验证

本记录验证离线模块 **Singer 联合源的连续条件界和原窗口适配**。源契约、公式及验收边界见 [理论说明](../reference/CONTACT_SINGER_CONTINUOUS_SOURCE.md) 和 [构建记录](../guides/CONTACT_SINGER_CONTINUOUS_SOURCE_BUILD.md)。机器可核验证据及逐文件 SHA 在同目录的 `CONTACT_SINGER_CONTINUOUS_SOURCE_EVIDENCE_INDEX.json`。

## 范围和合同

模块消费原 Producer 的21格四通道联合球、有效性/支持/年龄及 `SYNTHETIC_AGE0` 时钟，输出201个连续时间点的6DoF均值与条件球，并只在严格 `H <= 1 s` 内把原20个端点交给窗口适配。它复用冻结的 Singer 状态转移和全运动界 `(2 m/s, 5 m/s², 3 rad/s, 1 rad/s²)`，不调用旧 CA 球，也不缩小端点球、放宽 5 mm 必要半径或增加可信时域容差。

适用范围是规范仿真、原对齐观测和显式 `SYNTHETIC_AGE0`。连续结论以已冻结的21格联合事件为条件，不是无条件真实安全概率；它不构成 runtime/execution 资格。GT 只出现在独立数值重放与评价，不进入 Producer、source guard 或窗口请求。

## 结果

已冻结的数值表 SHA 为 `6d150f79decf5bc7aa5b6e5d08134e9429e8640e74617a0f649aea1c552b1ccc`；qualification 和 derived proof 的 SHA 分别为 `dd5d1b925e1988af94008a8c9b3f277b72ef6c7cde8507baad1594604edaf727`、`43728c1bad555fc19af2c1d0407d73a408a1f5d461aea5613eb6add78ca87a84`。guard 只新增该精确仿真合同，保留原合同和已有门限；terminal trajectory 也只接受同一 proof tuple。

两个隔离构建各自通过5项 builder 测试和7项 source/window 测试。独立 Python/SciPy 重放5项通过，C++ 测试结果经两次实际归档恢复后重放；修复独立测试中的文件句柄警告后再次重跑，5项仍全部通过且无警告。跨模块相关回归11个目标共158项通过，包括协议测试7项。包级 `aruco_precision_landing_cpp` 另完成140个CTest入口，CTest报告0失败；`colcon test-result` 汇总711项、0失败、0跳过（该摘要同时列出CTest入口和GTest XML中的案例数，不能与158项回归相加当作互斥样本）。

固定开发/校准/测试分组的9个完整episode已逐字节归档、实际恢复并独立重放：5个development、2个calibration、2个held-out test；共5409帧、3601个有效起点、723801个连续输出点及52812次原 binder 尝试。归档和索引均逐个登记 SHA。测试集只用于独立评价，没有据此重拟合校准界。

对9份完整归档的两套实际构建输出又逐成员核SHA并逐帧对比，5409帧、108180个端点/构建的分类、窗口判定及路径裕量字节一致。固定probe全5409帧均为零命令：1808帧因 `H=0` 未执行，2591帧因没有接触可行窗口留在 `WAIT`，1010帧因固定状态违反原硬路径几何/边界进入 `RECOVER`。端点拒绝共9940个 `INVALID_TIME`、19190个请求几何/状态拒绝、51802个必要gap集合为空、15960个过期观测、18个严格wire时域超界、10260个不支持起点及1010个初态/来源身份拒绝。它们是该固定输入probe的窗口分类，不能外推为完整任务失败率或着陆评价。

每帧分段耗时来自保存粗传感器帧读取/解析、source builder、窗口/binder、显式输出及cost-record计时。表内为毫秒，P95/P99使用逐帧线性分位数。它不含图像生成/检测、完整估计owner和任务状态机，也不含NMPC求解、plant执行、逐帧fsync或进程退出；它不是完整上游周期耗时或WCET。

| Primary阶段 | 均值 | P95 | P99 | 最大值 |
|---|---:|---:|---:|---:|
| 粗帧读取/解析 | 0.004725 | 0.009407 | 0.014571 | 0.026137 |
| source builder | 0.202252 | 0.318794 | 0.451293 | 0.503151 |
| publisher + 窗口/binder | 0.804715 | 1.563002 | 2.402465 | 3.751377 |
| 累计至输出 | 1.037069 | 1.907551 | 2.939025 | 4.161551 |
| 累计至cost record | 1.037394 | 1.907865 | 2.939534 | 4.161895 |

| Reproduced阶段 | 均值 | P95 | P99 | 最大值 |
|---|---:|---:|---:|---:|
| 粗帧读取/解析 | 0.004482 | 0.008376 | 0.010840 | 0.017062 |
| source builder | 0.199091 | 0.306643 | 0.330758 | 0.478339 |
| publisher + 窗口/binder | 0.790999 | 1.548581 | 1.726521 | 2.907310 |
| 累计至输出 | 1.019273 | 1.890232 | 2.090874 | 3.278663 |
| 累计至cost record | 1.019596 | 1.890547 | 2.091174 | 3.278962 |

两套输出均没有单帧超过50ms；这只约束上述离线模块路径。全部4912个有39维路径证书的帧中，初态裕量确有负项，与固定probe被原几何门拒绝相符；不把它解释为终端NMPC或接触约束结果。完整逐帧分类、全部39维裕量、分段计时及归档成员SHA见证据索引指向的审计JSON和原始`.sjc`归档。

重放保留了窗口拒绝的真实原因。部分起点上最后一个 wire 时间与起点的 binary64 差值严格大于1秒，20个端点中只有19个在原时域内；适配器按严格合同拒绝超界端点，没有加 epsilon。固定 probe 状态还违反原硬路径几何约束，原5 mm必要半径门在该冻结输入下拒绝全部捕获机会。结果按原状态机归为 `RECOVER` 或无命令的 `WAIT`；这只是 source/window 集成负例，不是 `COMMIT`，也不是controller或接触成功。

一次全工作区 Release colcon build 在 `aruco_detector` 和 `aruco_precision_landing_cpp` 完成后进入 `moving_deck_sim`，随后因 `/var/tmp` 所在根分区写满、event logger 报 `ENOSPC` 而中断，外层退出码为 `-15`。因此**全工作区构建仍未通过**；保留原失败日志与不完整前缀。本轮专门对已构建的控制包运行colcon测试和结果汇总并通过，不以它替代整个工作区构建。

## 仍未闭合

本模块不处理 IMPACT A-PRED COMBINED 的 tick272 `54.448765 ms` 超时，也没有重跑原始 raw4/raw0 冻结失败输入与 donor/actual-previous 历史来证明捕获门修复。它没有接入完整观察生成、在线估计 owner、`WAIT/COMMIT/RECOVER/ABORT` 执行控制、终端 NMPC 求解器或独立 plant 执行评价；没有非对齐延迟、视觉失效后粗传感器连续恢复、真实首次接触/反弹/驻留试验，也没有完成共同执行模型的冻结基线、三组共同约束权重及必要消融。

SITL、在线接管、真实动态接触、正式采集及实机仍保持禁令。项目目标状态为 **GOAL ACTIVE**；本模块不报告着陆成功。
