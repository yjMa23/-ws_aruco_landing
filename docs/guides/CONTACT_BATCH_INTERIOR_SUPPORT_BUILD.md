# 批量原始—对偶支持构建与有限验证

2026-10-24，实施前。理论及全部固定数值/停止门见`docs/reference/CONTACT_BATCH_INTERIOR_SUPPORT.md`；该候选仅test-only，不接现有source/控制器。新增文件只落`test/contact_batch_interior_support_offline`，复用旧Problem/Interval头，不修改旧后端/共享安全门。禁止将合成资格或静态筛选称为完整源资格。

依赖：系统Ubuntu22.04、GCC11/CMake3.22、C++17、已安装Eigen3.4.0/GTest1.11、Python3.10标准库；真实driver后续若用nlohmann_json/OpenSSL，须在首次实际输入前声明其既有版本/实际库闭包。本轮无新依赖安装/下载，不用ROS/GPU/LP库。Eigen只做本次n≤8 LLT，不缓存逆、无jitter。Release `-O2 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror`，FE_TONEAREST，不使用fastmath/flush-to-zero。

数据流：同步原P/key坐标/revision→一次准备原与数值缩放行→同P≤20个q的批量Newton→原模型严格point与λ/向外U→可选联合phase分类→拥有必要结果；异常全失效。输出有完整revision/原因/所有原λ及point；deadline为真实steady_clock绝对期限，结果有效仍不授source或控制采用。

实现次序：先新增`batch.hpp/.cpp`及合成GTest，复现解析支持和phase；再新增独立标准库读者/实际driver，不能在合成与复制源隔离构建通过前调用任何原真实P。当前理论不授权完整battery或source。测试须核旧猜测在新完整RHS不合格时不能复用、坐标变化清猜测、deadline错版后更高revision恢复，零q不代替非空证明。

仓库根构建：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_batch_interior_support_offline -B build/contact_batch_interior_support_20261024/development -DCMAKE_BUILD_TYPE=Release
cmake --build build/contact_batch_interior_support_20261024/development -j2
ctest --test-dir build/contact_batch_interior_support_20261024/development --output-on-failure
```

预期产物`libbatch_interior_support.a`、`batch_interior_test`，GTest退出0；输出只在build。复制新模块和引用的`contact_native_support_offline/native_support.hpp`、`contact_joint_strip_offline/interval.hpp`及其直接头依赖到空隔离树，按同命令另建/测，记录编译器/依赖版本/完整命令及源码/ELF/实际ldd SHA。不存在依赖或数值异常须保留原失败，不用新profile救回。

真实筛选在后续另冻driver/reader/原6模型120输入/原固定L/所有依赖SHA和父进程完整计时合同后，最多一次。所有120支持及完整输出≤25ms才过筛；不删失败/零q/初始化，不把内部计时当outer，不把25ms当完整源50ms或公平80%通过。任何失败STOP，不扩大参数搜索；全部原约束、旧失败和未完成闭环保持。
