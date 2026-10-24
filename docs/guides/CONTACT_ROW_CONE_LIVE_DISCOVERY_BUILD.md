# 原行族真实现场发现构建合同

代码前阅读CONTACT_ROW_CONE_LIVE_DISCOVERY。仅在既有test/contact_row_cone_offline增加live_backend.hpp/.cpp、live_probe.cpp、live单元及live输入/独立适配读者/runner；kernel/score/certify/QR与旧probe保持ec3d5f8逐字节，旧源/共享门/NMPC/plant不改。

复用原Transaction和WitnessBank源，不修改它们或复制另一套LP/严格mix。CMake增加live目标，依赖原lp_solve5.5.2.5-2build2提取的25匹配头（build/contact_persistent_lp_design_20261023/dependency/headers_prefix/usr/include/lpsolve）及/usr/lib/lp_solve/liblpsolve55.so，动态库SHA f7c840303366f87ea113c44a8aa1d3eaeca9eafbec72d716d9c84e25636c1576；显式传LPSOLVE_INCLUDE_DIR/LPSOLVE_LIBRARY，不隐式查找或使用静态库，其他Eigen3.4/GTest1.11/nlohmann3.10.5/GCC11.4/C++17/Python3.10同RowCone BUILD，无新增下载。原-O2/-fno-fast-math/-ffp-contract=off及FE_TONEAREST/MXCSR0xe040门不变。

live Backend拥有完整不可变模型，首次访问才创建Transaction和WitnessBank；所有创建/同步/真实support/必要phase/strict offer/MIX构造都在Frame.solve内或数学时钟内。异常返回可序列化invalid，不重新选择solver。每次raw立即CBOR输出，Frame失败时stderr保留原因，进程非0，不能借部分完整组过门。

测试先合成非退化P：真实支持/phase、numeric但非strict需要MIX、所有非负canonical映射、旧点不入native、原P版本/期限/nonfinite、输出截断/缺失/负λ/错误严格点/错组、parent超时保留。独立读者不执行LP/QR；根据每条discovery raw还原严格点并适配原完整证书读者，其最终固定点仍来自独立旧输入，不能给未访问叶拿旧λ。完整原原语与新增live测试在新development/空复制源isolated重建；必要前置通过后才能一次实际。

RUN build/contact_row_cone_live_discovery_20261024。先SHA冻结本文/理论与ec3d5f8四个核心文件。构建使用原module新-B为RUN/development，新增live probe。live输入只剥离旧670的预计算oracle字段并独立逐值核验；完整原输入只给准备/独立reader，不给native。runner调用前复制实际源/ELF/依赖/输入，冻结SHA；输出使用未存在actual目录。新LP raw/phase/MIX、所有原行族证明与失败完整输出。670/134/25ms/50ms门见理论，不用旧450ms。

当前profile任何失败即STOP，无参数搜索或扩5500。按AGENTS在规定环境另执行全仓build/test/test-result（可对同一已隔离生产树增量重验；日志新名、完整命令保留），并核生产源未变。只精确本地提交相关源/文档/小fixture，排除CSV/build/install/log和大归档，不push/删除证据/启动节点。

实际构建参数：`-DCONTACT_ROW_CONE_LIVE=ON -DLPSOLVE_INCLUDE_DIR="$PWD/build/contact_persistent_lp_design_20261023/dependency/headers_prefix/usr/include/lpsolve" -DLPSOLVE_LIBRARY=/usr/lib/lp_solve/liblpsolve55.so`。默认OFF不改变原standalone依赖或目标；ON时校验同原库SHA。等效隔离复制匹配25头到隔离树并显式传该头目录，实际库仍原外置动态库。开发前仅依现存核心CMake/BUILD更正草案依赖位置，草案与原冻结记录保留，尚无算法代码。
