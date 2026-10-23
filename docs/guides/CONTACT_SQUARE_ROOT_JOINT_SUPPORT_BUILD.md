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

实施补充：调用者与独立核验见`CONTACT_SQUARE_ROOT_JOINT_SUPPORT_IMPLEMENTATION.md`，原代码前补充在RUN的`implementation_contract_before_code.json`及`probe_contract_before_code.txt`。实际产物为`square_root_joint_support`、`square_root_joint_test`、`square_root_synthetic_probe`、`square_root_newton_probe`。系统依赖Eigen3.4.0、GTest1.11、nlohmann_json3.10.5、Python3.10.12、GCC11.4/CMake3.22.1来自Ubuntu已装包；若空机缺失：`sudo apt-get install build-essential cmake libeigen3-dev libgtest-dev nlohmann-json3-dev python3`（本轮不下载/安装）。无附加环境变量。头只引用相邻`contact_native_support_offline/native_support.hpp`的Problem类型及`contact_joint_strip_offline/interval.hpp`；不链接旧solver/certify。

构建后验证（输出路径必须未使用，失败原件不覆盖）：

```bash
build/contact_square_root_joint_support_20261024/development/square_root_synthetic_probe > build/contact_square_root_joint_support_20261024/synthetic_check.jsonl
python3 src/aruco_precision_landing_cpp/test/contact_square_root_joint_support_offline/verify_synthetic.py --raw build/contact_square_root_joint_support_20261024/synthetic_check.jsonl --output build/contact_square_root_joint_support_20261024/synthetic_check_report.json
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_square_root_joint_support_offline -p 'test_*.py' -v
python3 src/aruco_precision_landing_cpp/test/contact_square_root_joint_support_offline/test_newton_cli.py --binary build/contact_square_root_joint_support_20261024/development/square_root_newton_probe
```

等效隔离：在全新`isolated/repo/src/aruco_precision_landing_cpp/test`复制新模块（排除`__pycache__`）及上述两个相邻头；以复制树为`-S`、新的`isolated/build`为`-B`重复构建、CTest、两个Python命令与synthetic probe/reader。实际只需系统依赖；不得连接原build或未声明的用户路径。原语/整个合成批及复制源读者全部通过后，`run_recorded_step.py --binary <新ELF> --trace <原冻结诊断stderr.jsonl> --output <全新目录>`才允许执行一次原快照affine线性步。driver绑定SHA固定的原trace、输入、模块/实际编译头/运行库及自身；目录独占，输出close/fsync后计父outer，再独立Fraction核原w/s消元和三个KKT门。复制源只读同一actual输出，不再执行该实际步；任一门失败STOP，不进入原六模型LP。原trace由CONTACT_BATCH_INTERIOR_DIAGNOSTIC_EVIDENCE_INDEX定位；其实际路径不是新部署依赖，字面SHA必须同一。

固定原六模型合同见`CONTACT_SQUARE_ROOT_JOINT_SUPPORT_SCREEN.md`，新增产物`square_root_screen_probe`。先以`SCREEN_PROBE=<本次screen ELF绝对路径> SCREEN_LOG_DIR=<本次全新日志目录>`运行上述unittest discover，预期19 Python（11证书+8合成driver）；不得让SCREEN_PROBE缺失跳过后宣称通过。全套Cpp在开发/复制源再测，合成输出reader与单线性步读者均须通过。screen driver只接固定协议；合成toy各项身份相同但物理矩阵是解析盒，不读真实文件。实际调用入口（输出目录必须不存在）：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_square_root_joint_support_offline/run_screen.py --binary build/contact_square_root_joint_support_20261024/development/square_root_screen_probe --inputs build/contact_primal_stream_20261023/inputs/screen.jsonl --lowers build/contact_primal_stream_20261023/independent_lower_once/lower_witnesses.json --evidence build/contact_square_root_joint_support_20261024 --output build/contact_square_root_joint_support_20261024/actual_screen
```

runner要求两份`synthetic_complete_report.json`、`python_screen_tests.log`、`ctest_final.log`（开发RUN根和`isolated_screen`根），以及同raw的两份`actual_recorded_affine`独立报告相同；六个核心头/cpp必须仍与单线性步freeze逐SHA相同。运行前冻结依赖，父完整outer后核全部protected未变，独立screen读者退出0才代表此筛选数学与成本全过；任一FAIL则STOP，不重试。正式源/命令/plant资格另验。

当前结果（2026-10-24，代码前合同的后置状态）：已实现并执行唯一原120，数学通过但完整66.794145ms超25ms，固定候选STOP，**不得重跑上述真实命令**。结果及原件见CONTACT_SQUARE_ROOT_JOINT_SUPPORT_VALIDATION/EVIDENCE_INDEX；本文件早先“尚未实现”为代码前快照。筛选后只读回归额外需要复制相邻`contact_batch_interior_diagnostic_offline/fixtures/case0_llt_failure.json.xz`（20792B、SHA见索引），以及新模块的三份小夹具；六文件的数值算法/profile保持；筛选后两个cpp只扩环境拒绝mask至0xe040，原版本保留，不重新运行实际输入。最终26 GTest、23 Python（包含4已见真实投影及数值失败→高revision恢复）和全仓结果以最终收据为准；复制源补回归不执行真实LP/原线性步。所有源/窗/控制目标仍未验收。
