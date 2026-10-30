# Observed STATIC 真实墙钟物理封装构建

先阅读 `docs/reference/OBSERVED_STATIC_STRICT_SCHEDULING.md`。本文件仅构建和运行
局部 GTest，不执行 mission、Source/NMPC、完整功能任务或 strict 任务。

要求已有项目 C++17/Eigen3/GTest 环境和原 observed STATIC 构建产物。
`strict_plant.hpp` 不增加依赖；使用标准库线程和原 actual-contact evaluator。
所有输出与临时文件须在工作区 `/home` 文件系统内，不能写满的根分区或 `/tmp`。
以下命令从工作区根目录执行，构建目录可替换为已按原 observed 文档构建的同版本目录：

```bash
strict_base_build="$PWD/build/contact_observed_static_20261028/build"
strict_test_build="$PWD/build/observed_static_strict_local"
mkdir -p "$strict_test_build/tmp"
export TMPDIR="$strict_test_build/tmp"
export TMP="$TMPDIR"
export TEMP="$TMPDIR"
export CONTACT_OBSERVED_STATIC_STRICT_TEST_ROOT="$strict_test_build"
c++ -std=c++17 -O2 -Wall -Wextra -Werror -fno-fast-math -ffp-contract=off -pthread \
  -Isrc/aruco_precision_landing_cpp/include \
  -Isrc/aruco_precision_landing_cpp/test/terminal_nmpc_offline \
  -isystem /usr/include/eigen3 \
  src/aruco_precision_landing_cpp/test/contact_observed_static_offline/strict_plant_test.cpp \
  src/aruco_precision_landing_cpp/test/contact_postcapture_offline/contact_postcapture_evaluator.cpp \
  src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/terminal_continuous_plant.cpp \
  "$strict_base_build/libobserved_static_terminal_math.a" \
  -lgtest_main -lgtest -o "$strict_test_build/strict_plant_test"
"$strict_test_build/strict_plant_test" \
  --gtest_output="xml:$strict_test_build/strict_plant_test.xml"
```

测试每次创建新的证据子目录，保留原 Trace 的 contact input/steps/summary/dwell 文件。
预期所有 `ObservedStrictPlant` 用例通过；测试应覆盖 start 前零推进、实际线程推进、
历史网格采样、60 ms 结果过期、实际 cache 身份不被重置、未投影的 box/slew 拒绝和
TERMINAL 执行球拒绝。失败日志及编译/运行 argv、源码/ELF 身份必须保留。
`CannotAdoptBeforeActualWallStateIsProven`还须验证真实最终wall晚于物理cursor时
明确拒绝，旧cache/old/adoption不变且不置Trace failure。当前实现没有该wall点的
状态证明，不能声称局部实测成功采用；原50ms边界测试以事前不同old/cache核对。
独立reader仅允许实际采用时间与gate精确相同，合成同刻正例不代替实测采用资格。

集成由 observed strict 生成器负责：按原初态先构造 Trace，将其引用与相同初始
`StrictSnapshot` 传给 `StrictPlant`，再显式 `start()`。控制任务只使用 snapshot/
sample 和 commit；不能再自行调用 Trace::step、修改实际 cache 或写回实际状态。
所有原功能目标和原 Trace 默认行为均保留；局部测试通过不能替代完整任务与真实
strict 调度评价。
