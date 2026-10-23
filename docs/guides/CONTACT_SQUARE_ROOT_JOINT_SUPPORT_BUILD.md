# 平方根联合支持构建合同（实施前）

2026-10-24，数值方法/混合证明/固定门见`docs/reference/CONTACT_SQUARE_ROOT_JOINT_SUPPORT.md`。尚未实现。只新增test-only `contact_square_root_joint_support_offline`，不修改已STOP的`contact_batch_interior_support_offline`，不接source/controller/plant。复用旧Problem/Interval和已装Eigen3.4.0/GTest1.11/nlohmann3.10.5/Python3.10.12/GCC11/CMake3.22；不下载依赖，无ROS/GPU/旧QR模块链接。

先实现最小平方根Newton helper及见证池/τ证明，再将其用于同P批次的全部方向和phase。公开结果须保留raw x/λ/fullnumeric、同P下界来源（单点或x/c₀/τ）、B/C/U/L和revision/时钟/原因，不能把下界见证当实际UAV状态。源/ELF/依赖、理论与所有调用者（driver、独立读者、GTest、fixture、CMake）须在第一次真实输入前全部冻结。

按普通C++17 standalone CMake/Release构建，编译`-O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off`，FE_TONEAREST且FTZ/DAZ关闭。新原语仅Eigen HouseholderQR序列和上下三角求解，不生成GᵀDG、不用逆、jitter或后备profile。零/非有限R对角、sqrt比值或中间值失败即拒绝。

测试：解析n2/n7 Newton步和原KKT残差；已见LLT快照的单线性步按理论尺度化backward error≤1e−12（不重跑其LP）；原严格点/联合点、tiny出界的合法凸组合下界、无中心/边界τ=1/τ=0、不可行中心、池错版、非有限、超时及更高版本恢复。独立Fraction逐原完整P/盒证明下界、canonical λ非负、原残差U/固定L紧致性；所有分支和原安全门在新模块/复制源隔离构建验收。

上述过门后才新增固定6/120实际driver，并按原输入/lower SHA和新的完整父outer协议冻结，只运行一次；120全数学且outer≤25ms才继续完整开发，任何失败STOP。完整源init/长失效reacq和必要编码/输出50ms、同参考连续窗口及实际采用Tc100ms仍另验。原数据/旧FAIL/基准/禁令保持，所有已见仅回归，源及完整目标未完成。

创建模块后，在仓库根执行（使用全新build目录）：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_square_root_joint_support_offline -B build/contact_square_root_joint_support_20261024/development -DCMAKE_BUILD_TYPE=Release
cmake --build build/contact_square_root_joint_support_20261024/development -j2
ctest --test-dir build/contact_square_root_joint_support_20261024/development --output-on-failure
```

预期为平方根Newton/见证库静态库及GTest可执行、独立标准库读者；实际名称在创建CMake前明确。复制新模块及引用的Problem/Interval头到空树按同命令另建/测，系统依赖版本/实际ldd闭包另列，不依赖原build或用户隐式路径。Householder序列作用y后只取head(n)，R取matrixQR().topLeftCorner(n,n)的上三角。完整原输入/ELF/所有支持及新下界见证的真实编码/输出成本必须由后续冻结driver计时，不以该helper测试替代source50ms。
