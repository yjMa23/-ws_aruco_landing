# 叶内齐次关联支持构建合同

2026-10-24代码前，理论CONTACT_CORRELATED_UNION_SUPPORT。新test-only模块contact_correlated_union_offline，不改旧源/候选/控制器。复用Problem、Interval和长度帧CBOR头及独立wire.py；不增加下载/依赖。与原Ubuntu工具链一致：GCC11.4/C++17、CMake3.22、GTest1.11、nlohmann_json3.10.5、Python3.10标准库。依赖包build-essential/cmake/libgtest-dev/nlohmann-json3-dev/python3。Release与-O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off；FE_TONEAREST、MXCSR mask0xe040为0。

原数据流是完整P/box/q/c/版本→稀疏非负λ的当前原叶投影→每叶残差/界→逐叶min/并集max→严格原点L和有限发现顺序。kernel.hpp/.cpp提供无ROS普通C++帧对象，拥有输入、generation严格增/observed严格增/now不回退，stale、非有限、负λ、维度/版本/覆盖/期限错误整帧失效，仅较高generation可恢复。最多4096叶、n2/7、原行≤2048，无跨版本投影复用。probe只消费已付回放oracle，计完整实际输入/输出成本，不控制plant或授命令。

代码前冻结本理论/BUILD。先GTest验证原行+显式盒映射、正/负/零方向、非负残差上界、叶关联反例（分别max会松，叶内表达式保持）、全叶max/min次序、完整覆盖、原revision0、异常/时钟/失败恢复。Python独立Fraction从原A/b/box/q/c展开λ及原点，不导入producer算法，核每个访问及最终证书、全局gap和原身份；增量投影缓存只能是同P版本，坏输入/CBOR截断/进程失败/超时留痕/资格门测试。复制新模块与相邻三头到空树按同CMake/Python重复全部合成。

仓库根，新RUN build/contact_correlated_union_20261024：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_correlated_union_offline -B build/contact_correlated_union_20261024/development -DCMAKE_BUILD_TYPE=Release
cmake --build build/contact_correlated_union_20261024/development -j2
ctest --test-dir build/contact_correlated_union_20261024/development --output-on-failure
CORRELATED_PROBE=$PWD/build/contact_correlated_union_20261024/development/correlated_probe PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_correlated_union_offline -p 'test_*.py' -v
```

合成/复制源隔离通过才单次原550，先复制所有实际源/头/ELF/输入/文档/前置证据，记录SHA/编译依赖/动态库。旧16,304,948B input及旧原始/报告保持，只读核原550点，实际读取/解析仍进parent成本。raw长度帧CBOR完整保留失败和耗时；必要门为全数学/覆盖/最终gap、访问≤110、数学≤25ms、完整outer≤450ms，见理论。任一失败停止，禁止后置改种子/树/精度/门或追加正式cal/test；旧发现/cap/参考成本不免费，本筛选无源50ms或窗口结论。通过后另冻真实发现/原5500/Taylor连续窗和完整源50ms，不能跳步。

AGENTS要求全仓三包另新build/install/log路径，在source /opt/ros/humble/setup.bash及ws_sensor_combined安装环境、原OSQP显式前缀下build/test/test-result；14已有VRX blob逐固定Git树核验后离线复制，不下载/启动节点。只精确提交相关源/文档/小回归夹具，不提交CSV/build/install/log、大归档，不push，旧证据全保留。

本固定发现法现已因227>110及数学32.394363ms>25ms停止；完整outer216.286448ms虽过450ms，不是源50ms。只允许单元/合成及同raw读者/审计重放，不再运行原native。实际前20 GTest/17 Python，最终20/20；新文件audit_pool.py及真实小夹具只读重核原已发表有限池。历史run_screen前置计数更新20，原实际版本完整留存，无真实重跑。

相邻依赖只需contact_native_support_offline/native_support.hpp、contact_joint_strip_offline/interval.hpp、contact_joint_dual_lift_offline/wire.hpp，复制新模块和三头保持test目录相邻结构到空树，按上述命令改-S/-B/探针环境路径重复构建测试；本轮isolated_typed_final/source/test是最终独立树。证据及全仓完整命令/环境/固定VRX blob收据见CONTACT_CORRELATED_UNION_SUPPORT_EVIDENCE_INDEX。

同raw重读，输出必须新路径：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_correlated_union_offline/verify_correlated.py --input build/contact_correlated_union_20261024/actual_screen/input.json --raw build/contact_correlated_union_20261024/actual_screen/stdout.cbor --output build/contact_correlated_union_20261024/review_new.json
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_correlated_union_offline/audit_pool.py --input build/contact_correlated_union_20261024/actual_screen/input.json --raw build/contact_correlated_union_20261024/actual_screen/stdout.cbor --qualified build/contact_correlated_union_20261024/actual_screen/independent.json --output build/contact_correlated_union_20261024/audit_new.json
```

收尾先合成复现Python bool False被当作原叶source=0的元数据类型缺漏，再加严格int门；同actual raw加强读者输出仍与原报告逐字节同SHA，无真实native重跑。原/加强读者版本都保留，数学公式与阈值不变。
