# 原任务策略可达性审计构建

先读并冻结[理论与范围](../reference/CONTACT_MISSION_POLICY_REACHABILITY_AUDIT.md)。新落点`test/contact_mission_policy_audit_offline`，RUN=`build/contact_mission_policy_audit_20261018`，全部输出必须新建；原baseline/源码/证据只读。沿用C++17/GCC11.4、GTest1.11及Python3.10/PyYAML，无新依赖。

1. 从父五份manifest解析coarse/events/metrics的精确archive/member/SHA，先核档案SHA，再逐文件实际提取/fsync/重读；保留原manifest和独立receipt，不能依赖已回收RAM副本。复制原YAML/当前源码及3005 metadata并冻结SHA。
2. 从实际events取得首次QUALIFIED_APPROACH和重捕获采用时的参考H/时间，生成10参数、dt=.05的cases CSV。探针只链接原`relative_descent_controller.cpp`，不写production CMake/YAML、不执行plant。依次调用原内核，保存到达.5或600步的全部序列。
3. 独立Python核全部转换、实际600记录与initial/physical33、反事实全序列的IEEE舍入和有理下界；异常/初态/阈值由原`test_relative_descent_controller.cpp`普通GTest覆盖。所有数值比较预算仅用于读者一致性，不改变原约束。
4. 封存提取输入/源/探针/原测试binary及完整输出、argv/env、退出/log/版本，再实际恢复逐成员核SHA。同步SYSTEM/NEXT/README/OPERATIONS，明确无新controller/plant、无物理不可能结论、无全仓构建新结论。本模块后继续联合不确定集与完整实际闭环，不以审计代替目标。

普通构建命令（从repo根，先准备全新RUN/tmp）：

```bash
MODULE=src/aruco_precision_landing_cpp/test/contact_mission_policy_audit_offline
RUN=build/contact_mission_policy_audit_20261018
export TMPDIR="$PWD/$RUN/tmp" PYTHONDONTWRITEBYTECODE=1
g++ -std=c++17 -O2 -I src/aruco_precision_landing_cpp/include \
  src/aruco_precision_landing_cpp/src/relative_descent_controller.cpp \
  "$MODULE/reference_probe.cpp" -o "$RUN/reference_probe"
"$RUN/reference_probe" "$RUN/cases.csv" "$RUN/reference.csv"
```
