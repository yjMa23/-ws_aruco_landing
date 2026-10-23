# 层级并集包含证书构建合同

2026-10-24，代码前。理论CONTACT_CERTIFIED_UNION_ENVELOPE。新增test-only contact_union_enclosure_offline，分为enclosure.hpp/.cpp（变换/两次Jacobi/树/非负块界）、test/probe、准备输入、回放及独立Fraction读者。只复用原Problem/Interval与已验证长度帧CBOR输出，不改旧候选或生产源/controller/plant。没有新LP/QR/GT调用，原已付oracle仅用于必要几何筛选。

Linux x86_64/GCC11.4/C++17、CMake3.22.1、GTest1.11、nlohmann_json3.10.5及Python3.10.12标准库；无新下载/安装。Ubuntu包build-essential/cmake/libgtest-dev/nlohmann-json3-dev/python3。-O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off，FE_TONEAREST且MXCSR0xe040为0。相邻Problem、Interval两头和contact_joint_dual_lift_offline/wire.hpp为声明依赖；独立wire.py可复制源复用。关键C++采用中文Doxygen。

实现前先冻结本理论/BUILD。C++构造式持有当前frame全部模型及节点，generation严格递增、原leaf版本和同一观测/reference时钟显式保存；非法/陈旧/乱序/期限/数值失败令frame失效，更高generation才恢复。模型限4096、n2/7、行≤2048、组必须完整覆盖该axis全部leaf，所有矩阵/逆/盒有限，包含无法证明则拒绝不猜测。原行/原盒均经变换保留，不合并成物理平均。

先解析仿射与harmonic变换逆、原盒投影/选中行证明、负中心残差sigma、单位盒、双叶不同坐标包含、相等/严格支配、完整frontier/缺失重复leaf、非有限/负λ/时钟/版本/期限/恢复。独立读者用Fraction由原P与记录C/S/s/q0/scale重建精确T/R，核逆恒等式；只对证明触及行缓存精确G*R，核两阶段界及全部节点触及行覆盖每个后代，重核原叶λ与严格点。不是重复producer Interval运算。

CMake目标union_enclosure、union_enclosure_test、union_enclosure_probe。在仓库根使用全新RUN：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_union_enclosure_offline -B build/contact_union_enclosure_20261024/development -DCMAKE_BUILD_TYPE=Release
cmake --build build/contact_union_enclosure_20261024/development -j2
ctest --test-dir build/contact_union_enclosure_20261024/development --output-on-failure
UNION_PROBE=$PWD/build/contact_union_enclosure_20261024/development/union_enclosure_probe PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_union_enclosure_offline -p 'test_*.py' -v
```

复制新模块和上述三头/独立wire读者至空树，保持test相邻结构，以空树为-S重复构建/所有测试和合成证明。输入/ELF/实际编译头/ldd、全部调用者与读者/文档在第一次原数据前冻结并复制源与ELF。准备器只读原275模型/2182battery/39600raw与旧独立报告，保留全部原约束和12固定组；输出原model与q0、oracle严格点/λ/常数/原耗时及SHA关联，不运行旧native。真实回放只执行一次，独占输出目录，全输出长度帧CBOR，不省失败/访问/覆盖事实。

必要数学/完整覆盖/访问≤110和条件outer≤450ms门见理论；回放不含旧发现或因果cap/reference实际生成，不等于source50ms。任一失败STOP，不运行新全源/正式caltest或改tree/收缩/参数重试。通过后才制定真实oracle/全864组/连续窗口/公平比较与完整源阶段，原50ms/5mm/Tc/状态/接触合同及所有旧失败/基准保持。交付按AGENTS另新目录colcon3包，不启动节点；git只精确小源/文档/回归夹具，不push/清理证据。

本固定候选已按协议STOP，当前构建仅供单元/合成与同raw读者重放，不再运行原native或准备新的完整源。实际前置为20 GTest/18 Python；STOP后增加单叶诊断修复、真实小夹具与进程超时部分输出回归，当前为21 GTest/22 Python。run_screen保留历史有限调用流程，其前置计数更新22；不得把后置测试当作重跑原样本的授权。原执行版本与当前版本都由证据索引绑定。另先复现后加强高generation的观测/调用时钟向前门，实际首次同步原样本无重跑。

同raw独立核验及只读诊断（输出须新文件）：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_union_enclosure_offline/verify_union.py --input build/contact_union_enclosure_20261024/actual_screen/input.json --raw build/contact_union_enclosure_20261024/actual_screen/stdout.cbor --output build/contact_union_enclosure_20261024/review_new.json
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_union_enclosure_offline/diagnose_relaxation.py --input build/contact_union_enclosure_20261024/actual_screen/input.json --raw build/contact_union_enclosure_20261024/actual_screen/stdout.cbor --qualified build/contact_union_enclosure_20261024/actual_screen/independent.json --output build/contact_union_enclosure_20261024/diagnosis_new.json
```

原revision=0合法；原连续λ长度等于完整原P行数，显式追加2n单位盒行仅补零，原P已有盒行不删除。reader核每个当前/旧复制源版本相同的原P/box；fixture仅单叶与根表达式算术，不冒充全组覆盖证明。复制源最终隔离落点isolated_clock_fixed/source/test，除新模块外需复制上述三头保持相邻目录，然后按同CMake/Python命令以隔离路径构建。AGENTS全仓构建必须先source ROS和ws_sensor_combined安装环境，再用已有OSQP显式前缀；本轮package_validate_sourced.py、14个VRX原blob核验及完整命令/环境/791测试收据见索引，不依赖网络新下载，不启动节点。
