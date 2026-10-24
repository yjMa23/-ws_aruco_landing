# 当前行族方向锥支持构建合同

2026-10-24代码前，理论CONTACT_ROW_CONE_SUPPORT。新增test-only contact_row_cone_offline，kernel.hpp/.cpp持有当前Frame模型/族/点，probe与准备/独立读者/有限运行器；不改旧源/旧候选/控制器/plant。复用Problem、Interval、CBOR framing/wire.py；Eigen3 3.4/GTest1.11/nlohmann_json3.10.5/Python3.10标准库，与原GCC11.4/C++17/CMake3.22工具链相同，无新下载。Ubuntu包libeigen3-dev/libgtest-dev/nlohmann-json3-dev/build-essential/cmake/python3。Release、-O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off；FE_TONEAREST/MXCSR0xe040=0。

先冻结理论/BUILD。实现薄QR（n×k，k≤n），不构造Gram/逆、不删微正行；所有λ新取当前原行，负/非有限候选拒绝，原全行残差和非对称常数先叶内合成。族缓存随Frame全量重建；generation/observed严格增、now不回退、原版本/覆盖、stale/nonfinite/期限/原oracle失败均整帧失效，更高generation恢复。资源1..4096叶、n2/7、原行≤2048、每axis最多256族；不加入运行时配置/未来架构。

合成先覆盖rank6/n7不方阵化、q在/不在行锥、负λ拒绝、近奇异残差不伪装最优、同族跨当前A和q重算、所有行/盒映射、旧点只在已访问模型且当前版本复用、raw oracle失败/时钟/过期/非有限/完整覆盖/恢复。独立Fraction只用原A/b/q/c/λ及严格点精确坐标展开证书，核公开残差、秩和完整每叶界/运行时gap，不导入producer选择算法。复制新模块及相邻三头至空test树同构建测试后，才一次原670；输入/ELF/源码/动态库/原始与前置证据调用前复制和SHA冻结，原旧raw/失败/基准不动。

新RUN build/contact_row_cone_support_20261024：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_row_cone_offline -B build/contact_row_cone_support_20261024/development -DCMAKE_BUILD_TYPE=Release
cmake --build build/contact_row_cone_support_20261024/development -j2
ctest --test-dir build/contact_row_cone_support_20261024/development --output-on-failure
ROW_CONE_PROBE=$PWD/build/contact_row_cone_support_20261024/development/row_cone_probe PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_row_cone_offline -p 'test_*.py' -v
```

输入准备只读原current550、原六case120及原DS连续/端点证书和独立报告；raw原λ长度等于原P行数，额外盒仅补零。所有原模型/查询/版本/时钟身份保留；120固定L只给读者。strict点以F字符串和最小向外坐标区间保留，两者不能串版本。输出长度帧CBOR包括全部发现、族、逐叶选中非负权重/残差/界、点来源/下界和全部失败/耗时，不回显未采用的内部试算但它们全计时。

必要门275/132/670全数学/原固定L/coverage，访问≤134，数学≤25ms、完整outer≤450ms，见理论。0新LP/源/GT，QR为本候选的真实新计算；旧发现为已付，仅回放oracle不能当真实LP成本。失败立即停该固定方法，不调参数翻案或推广；通过后才另冻真实发现/原5500/Taylor连续窗与完整源50ms。所有seen只回归。

交付前按AGENTS另三包build/test/test-result，在规定ROS/传感器环境及原OSQP显式前缀下执行；14已有VRX blob逐固定Git树验证后离线复制，避免下载和节点启动。只精确本地提交相关源/文档/小夹具，排除CSV/build/install/log、大归档，不push/删除证据。
