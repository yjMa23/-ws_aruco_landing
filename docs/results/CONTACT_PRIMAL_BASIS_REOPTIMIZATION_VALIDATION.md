# 原始基重优化的有限算子核验

2026-10-19。仅在显式新入口及query_slot的“旧顶点数值可行、方向变化”分支启用原始基；默认support/support_precise、原面、100替换/1e-9/一次固定后端不改。所有界复用原非负乘子/box残差向外证书，与数值顶点是否精确可行无关。

同12边形相邻方向旧实现实际CTest8，initial=2/3 pivots；修复后initial=3/1 pivot，不调用后端。失败源码、新测试、实际旧ELF/输入与退出保留。36项模块及65项持续源耦合C++通过，覆盖非法输入原子性、零方向、无效/奇异基、空集与204边形实际100替换Budget退出；原始/对偶没有分别获得100步。未调用新入口的默认Session16080支持、16120条非时间字节逐字节保持。

同40矩阵/16080查询与1680原参考逐Fraction核验exit0，最大宽化0、无效后端0；14414缓存、1666重优化、313次后端。完整构造/402查询/parse/JSON flush批mean/P95/P99/max为18.129/41.988/44.226/44.297ms，40批均未超过50ms。这只证明当前有限算子样本，未包含完整初始化/观测源/窗口/控制/plant，不能推出全源或未见实时门。

`build/contact_persistent_forest_primal_20261019`使用同原3005观测和冻结源码，实际exit0/144.787s，2198 ready/40轴初始化/10 yaw重捕获；108683164B原始文件通过显式--raw-output保留，逻辑链接/SHA在RUN。完整独立数学exit0/486.104s：460647行、182268支持、3495消费全dual、28585cap、430严格phase排除、72000连续区间通过；1742无效后端原诊断保留，不消费其失败值。随后6594锚点+8020连续节点/内部GT点0违反/理想false-safe0；4项独立读者损坏检测单元通过。

全部3005帧native mean/P95/P99/max48.030/151.553/309.530/2732.132ms、867 miss；非初始化ready2183帧57.783/166.931/304.810/524.342ms、837 miss；15次初始化10 miss，均按nearest-rank。原范围包含parse/append/初始化/支持/名义/200-cell/几何/frameflush，最终timing记录与reader/压缩/fsync另入wrapper，上游/窗口/owner/NMPC/采用/plant仍排除。不能因为全部平均<50ms而称源通过。

五scene理想区间仍75/470/1000/135/595ms，static min4.1591mm但只有5帧有理想cell；真实可达窗未验收，源门仍FAIL/H0。名义phase求解单独mean3.462ms（不含逐历史行构建）；20快照1080个标量锚点诊断显示原30s内static z名义偏离区间中心最高2.951mm，pitch0.002095rad，属于进一步检查居中参考的依据，不是实际状态或接触证据。

隔离冻结源码/vendor/input实际恢复后65 C++通过；冷算子16080/1680独立通过、16160非时间记录同一，冷40批max44.181ms/0 miss。原版无插桩源冷全3005/41782非计算时间字节同一，物理秒量不忽略；完整108690220B冷XZ实际重建/fsync/重读SHA `e1b5ab1977e2755c500dd8b249a61cdaee809585a6be93b69c468703799f02d8` 后仅回收可再生成功临时副本，base+970893时钟字面量保留。数学/GT仅在完整普通输出一致且base独立核验完成后复用。

公开算法及构建见[理论](../reference/CONTACT_PRIMAL_BASIS_REOPTIMIZATION.md)、[构建说明](../guides/CONTACT_PRIMAL_BASIS_REOPTIMIZATION_BUILD.md)、[重放说明](../guides/CONTACT_PRIMAL_BASIS_REOPTIMIZATION_REPLAY.md)及[证据索引](CONTACT_PRIMAL_BASIS_REOPTIMIZATION_EVIDENCE_INDEX.json)。没有新calibration/test/controller数据或控制/执行资格，完整Goal继续。外部raw迁移须按[存储合同](../reference/CONTACT_NATIVE_RAW_STORAGE_PATH.md)带上真实文件，链接本身不能恢复数据。首次事后测试数量列举遗漏LD_LIBRARY_PATH而退出127的记录保留；实际冷ctest此前已在正确vendor环境exit0，修正列举环境后实际总数65。
