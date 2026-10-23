# 分组共同双重校正构建合同

2026-10-24，4416d51后代码前冻结；理论见CONTACT_JOINT_DUAL_LIFT。新增test-only `src/aruco_precision_landing_cpp/test/contact_joint_dual_lift_offline`：batch.hpp/.cpp（新分组Batch/锚点发现）、lift.hpp/.cpp（完整加权G的一次多方向校正）、GTest、synthetic/screen probe、标准库CBOR解码与独立Fraction读者及小夹具。不改旧STOP模块，不接ROS/source/controller/plant。

复用相邻`contact_square_root_joint_support_offline/newton.hpp/.cpp`与`witness.hpp/.cpp`的已验证原语，不链接/调用其Batch；Problem/Interval两个相邻旧头保持。新Batch的原单目标发现公式/60步/0.995/sigma/near/rho不变，只有固定context分组改变必要工作；不能把旧固定候选重新命名为通过。Lift只作本次完整加权G的QR/三角solve及反射映射，原非负与残差/gap门决定所有资格，失败没有逐q回退。所有公开关键C++用中文Doxygen。

依赖现有Linux x86_64上的GCC11.4/C++17、CMake3.22.1、Eigen3.4.0、GTest1.11、nlohmann_json3.10.5、Python3.10.12。无新安装/网络依赖，Python读者只标准库。空机对应Ubuntu包build-essential/cmake/libeigen3-dev/libgtest-dev/nlohmann-json3-dev/python3。Release统一-O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off，FE_TONEAREST且MXCSR mask0xe040为0。源码/实际编译头/ELF/ldd与driver/读者/理论/输入在首个真实调用前全部冻结。

CMake目标`joint_dual_lift`、`joint_dual_lift_test`、`joint_synthetic_probe`、`joint_screen_probe`。先解析的共享支持面、多支持面跨组失败、n2/n7、零/非有限/期限/错版/乱序/phase/数值失败及更高版本恢复，及相邻newton/witness测试；再独立Fraction核同P全部向外残差/可行混合/符号/紧致性、实际锚点/转移计数。原8解析/22支持读者可在显式singleton标记下复用，不省其旧安全门。

本地命令（RUN=`build/contact_joint_dual_lift_20261024`，日志/输出必须新文件）：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_joint_dual_lift_offline -B build/contact_joint_dual_lift_20261024/development -DCMAKE_BUILD_TYPE=Release
cmake --build build/contact_joint_dual_lift_20261024/development -j2
ctest --test-dir build/contact_joint_dual_lift_20261024/development --output-on-failure
```

复制源等效隔离：在空树保持test相邻目录结构，复制新模块、上述newton/witness四源、native_support.hpp/interval.hpp及声明的测试/夹具/独立读者；以复制树为-S、新目录为-B重复完整构建/Cpp/Python。不得链接原build或依赖未声明用户路径。screen driver先只用解析toy测试非法输入/输出/流帧/时钟/身份/版本/实际输出失败，所有门过后另冻结真实6/120唯一调用收据。

wire为每记录8字节little-endian无符号长度+原完整JSON值的CBOR（最大16MiB/record），整个流必须完整EOF。独立解码限制长度/深度/类型/有限值/尾随，保留浮点正负零及binary64精确值，拒绝不支持/不定长/tagged结构；证明每种native字段类型往返不变，不能删失败向量/输入literal/必要证书。prefix/编码/实际write/flush计每case与父outer，冻结/资格读者在外单报。

真实输入/固定L与完整原证书门同理论，120全部通过且42非零锚点、72转移、6零、完整outer≤25ms才允许新完整协议。任何数学/成本失败STOP，不更改分组/锚点/profile或重跑。完整连续窗/源50ms/可达采用/原plant接触驻留等目标仍未验收；所有旧证据不覆盖/删除，git只精确提交小源/文档/夹具，不含build/install/log/CSV，不push。

实施细化（实际输入前）：固定因子拥有隐式QR、d/w与一次G^T w投影，查询仅减此投影，不重复保存G或重复做同一矩阵乘法。单目标锚点/组lift的实际分解尝试分别计anchor_factorizations/lift_factorizations；nonzero_anchors表示固定非零锚点义务，只有全部锚点成功才等于已完成求解数。部分期限/异常的transfer_attempts与已开始transferred旗标一致，未开始方向明确无效，不以partial成功。数值profile/分组/资格门不变。

独立读者还显式复用相邻旧模块的verify_synthetic.py/verify_newton.py（只标准库数学，不调用producer）；隔离须复制这两文件及primitive_test.cpp，一共7份相邻源/头/测试/读者，另加Problem/Interval两头。Python测试需SCREEN_PROBE和SCREEN_LOG_DIR指向本次隔离ELF与新日志目录，禁止跳过合成driver。合成6例35义务中29合格、跨支持面6方向按门拒绝；不能要求所有合成方向通过而掩盖故意反例。

原始数据唯一调用（全部前置门过后才允许，输出目录必须不存在）：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_joint_dual_lift_offline/run_screen.py --binary build/contact_joint_dual_lift_20261024/development/joint_screen_probe --inputs build/contact_primal_stream_20261023/inputs/screen.jsonl --lowers build/contact_primal_stream_20261023/independent_lower_once/lower_witnesses.json --evidence build/contact_joint_dual_lift_20261024 --output build/contact_joint_dual_lift_20261024/actual_screen
```

runner要求开发RUN根及isolated根的ctest_counted.log、python_counted.log（17 tests/OK，无skip）、synthetic_counted_report.json全部过门。运行前将自身/全部新源、相邻7依赖、两物理头、理论/BUILD按原SHA实际复制保留，ELF也复制后核SHA执行该副本；系统编译头/ldd精确SHA外置。输入与固定L先全P重核但不进producer。完整parent outer含所有必要native处理及实际CBOR输出/close/fsync/exit，freeze/hash/独立资格另报。执行后再核protected未变。复制源只重读同raw，不再运行实际输入；任何失败STOP。

后置状态（2026-10-24）：唯一原120为119/120，model268/query1物理行210负权重严格拒绝，完整39.507920ms>25ms，固定候选STOP，**不得再执行本文件的实际输入命令**。未改分组/profile或补求解。最终22 GTest/22 Python（新增5只读真实投影），全仓3包791测试通过。独立读者布尔revision0漏拒只加强类型检查；暂存复核另补process退出0/冻结不变成功门（合成先复现），同raw报告不变；旧读者/测试在实际frozen_source可找回。结果/索引见CONTACT_JOINT_DUAL_LIFT_VALIDATION/EVIDENCE_INDEX，源/窗口/完整命令接触目标仍未验收。
