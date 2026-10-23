# 原旋转噪声cube状态相关外包络验证

2026-10-18，RUN `build/contact_state_rotation_enclosure_20261018`。同原20个development前缀、原噪声与父连续频率分区，按左乘旋转cube的Euler梯度积分收紧逐观测误差，使用已证明对偶更新右端；没有重求LP、使用GT选模或改变旧球。理论/构建和原源合同在实现前冻结。

20例全部完整，60项名义矩阵/时间导数及四球GT覆盖经恢复源码独立验证，exit0；精确对偶认证排除488个叶，保守父覆盖回退0，全部父分区逐项覆盖。噪声外界向外舍入最大余量1.508774178642012e-18。父58,304节点证明由固定SHA引用，不把新右端检查称重新执行全部父LP证明。

静态tick600在50/250/1000ms姿态球为.004161224009447002/.005728880949491551/.009661236555682762rad，位置球仍4.627119/5.545420/7.487394mm。理想名义对齐、零执行误差的50ms充分gap预算为5.383890mm，仍超过原5mm；没有可用窗口/控制资格。该理想预算并非必要排除，后续独立球乘积证明另见[排除记录](CONTACT_PRODUCT_BALL_CAPTURE_OBSTRUCTION_VALIDATION.md)。

数学5项、独立损坏证据3项通过；原谐波5、中心独立3、既有C++预测门25项回归通过。没有新全仓构建；历史791项不计为本模块验收。原始命令/环境、log、exit、源冻结、20结果及所有新支持均保存，主驱动/封存/独立读者退出码均0。独立全量检查277.351294s。

四进程批次内部109.224981s；每case集合更新mean/P95/P99/max=16.326949/50.425393/50.812607/50.909411s，20/20超过50ms。`raw_timing_ledger.json`保留输入/更新/序列化/到结果写出之前的全部样本和统计；不含父识别、像素、一般窗口、NMPC、命令采用和plant，不能作完整deadline验收。该时延明确FAIL，H0，landing_success=null。

复现入口见[构建](../guides/CONTACT_STATE_DEPENDENT_ROTATION_ENCLOSURE_BUILD.md)，原预测档案及逐成员真实恢复为`rotation_predictions.tar.xz`、`prediction_archive_manifest.json`、`prediction_actual_restore.json`；最终元数据/文档/源码封存另见[证据索引](CONTACT_STATE_DEPENDENT_ROTATION_ENCLOSURE_EVIDENCE_INDEX.json)。父档案/原输入/旧失败、5mm/Tc/50ms/约束保持，无stage/commit/push。
