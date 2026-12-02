# 限定数值域离线筛选复核证据

2026-12-02。冻结 analytic_heave_roll、seed 0、epoch 20260923。实现位于独立 test-only 目录。正式证据在 [verified](verified)，数学证明见 [数值域说明](../../docs/reference/CONTACT_DYNAMIC_WINDOW_SUPPORT_NUMERICAL_DOMAIN.md)，命令和依赖见 [构建指南](../../docs/guides/CONTACT_DYNAMIC_WINDOW_SUPPORT_NUMERICAL_DOMAIN_BUILD.md)。

## 核验结果

33 个固定输入 SHA-256 在前后均匹配。C++17 命令行筛选器与浮点环境测试在独立目录构建。整包最终运行 17 s，日志 178 字节。测试对照还重新编译旧 CLI，复现封存请求的旧固定姿态 EXCLUDED。100 位复算显示该请求的目标 roll 与 Body roll 相差约 3.43e-19 rad。新版对同一请求返回 UNKNOWN / UNSUPPORTED_NUMERIC_DOMAIN。两份结果、原请求及 100 位复算读数均已保存。

| 冻结指标 | CENTER_RELATIVE | CONTACT_POINT |
|---|---:|---:|
| 请求 | 41 | 41 |
| 已接触，保持未知 | 5 | 5 |
| 预接触候选 | 954 | 954 |
| 四足 4 mm spread 排除 | 13 | 15 |
| 附加正加载 2 mm spread 排除 | 33 | 34 |
| 固定姿态排除 | 50 | 47 |
| quiet 时钟排除 | 72 | 72 |
| 固定命令排除（下一采用与指定采用） | 0 / 0 | 0 / 0 |

逐请求、逐候选及逐分类与冻结归档对照，差异为 0，详单为 [differences.json](verified/differences.json)。冻结集 336 个排除判定均有独立正余量见证。各条件的最小正余量为 4 mm 门 4.9500e-5 m、2 mm 门 3.7742e-5 m、固定姿态 7.1000e-7 rad、quiet 时钟 0.0500 s。100 位复算还检查 83 条对抗请求和 2 行非法 JSON。覆盖相位两端、零振幅域外、整数、未来发布、采用链、角速、部分保持、符号翻转、恰边界、已发布节点和固定目标零速可达。随机样本只使用本测试 seed 20261202。没有发现虚假排除或外包失配。覆盖集仅测试已证明的数值外包；域内任意输入的保守性依据逐步舍入及余项证明。

全检查集相对路径最大向外松弛为下侧 2.962e-14 rad、上侧 3.098e-14 rad；足对差区间最大向外松弛为下侧 1.791e-15 m、上侧 1.707e-15 m。逐指标误差、检查计数和构造见 [verification.json](verified/verification.json)。原数学阈值与时间轴保持。已发布节点只使用其当前姿态和角速上界。固定 deck-aligned 测试仅表达该具体参考姿态。

初次正式复现的浮点环境回归测试发现 DAZ 会使普通浮点比较将两个次正规数同时视为零。一次同根因本地修正改为比较位表示。保留 [初次复现日志](reproduction/tests.log) 和 [前期扫描](initial-validation/verification.json)。最终运行覆盖非最近舍入、FTZ、DAZ 和有效环境，首次失败没有产生冻结分类排除证据。

## 提前准备结论

1001.700 s 的两臂状态均未排除原 1001.795–1001.800 s 名义搜索窗口的冻结候选。1001.750 s 的两臂状态对窗口内全部四个归档候选均排除 4 mm 四足门、2 mm 附加门和固定 deck-aligned 姿态。名义触地 1001.800 s 的 spread 下界分别为 5.1461 mm 和 5.2956 mm。原 tc 为 1001.000 s，原物理窗口记录为空。1001.850 s 的下一冻结候选重新未被这些必要条件排除，剩余约 50 ms 可启动 quiet。1001.900 s 候选的启动余量区间跨零，且没有连续 quiet 证明。1001.800 s 名义触地距 deadline 约 200 ms，距最迟开始 quiet 约 100 ms。详见 [preparation.json](verified/preparation.json)。

归档首触分别为 1001.7999013725895 s 和 1001.799901398925 s，第一足分别为 0 和 1。仍有足间隙达到 9.58 mm 和 9.74 mm，两臂第一次触后采用的 roll 变化都达到 0.15 rad/s 的单次 slew 上限。在 quiet cutoff 处仍有约 8.20 mm 和 8.37 mm 的足间隙。逐足原法速、前态和采用记录见 [sealed-contact-observations.json](verified/sealed-contact-observations.json)。

因此保留 1001.700 s 作为两臂更早的姿态准备判断点。下一项有区分力的观测是同一时钟下，跨 1001.700 与 1001.750 两个采用点记录实际采用前后姿态、角速与饱和，再在事件时刻对齐逐足间隙、法速和载荷，连续覆盖 first-touch 到至少 100 ms quiet。此处的筛选只给出冻结候选的必要条件。完整支撑进入、连续 quiet、1 s 驻留与真实海况能力仍待证据。

科研映射为 dynamic_window_and_contact。原 2/8、物理主 A/B 0/1 和旧 STOP 保持。无新运动数据。此报告供本机独立审查，ChatGPT 独立里程碑验收与后续 Git 远端读回待授权流程处理。
