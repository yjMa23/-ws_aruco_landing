# 当前状态 Taylor 标量核验证

2026-10-19：只完成标量数学模块，完整预测源模式尚未接入，H0、源门和完整离线 Goal 未通过。输入是已认证的同一时刻 p/v/a 区间和物理三阶绝对界 J；本模块不产生这些支持证书，也不修改实际状态。理论及构建说明先于实现，见 CONTACT_CURRENT_STATE_TAYLOR_FORECAST / BUILD。

`build/contact_current_state_taylor_20261019` 保存实际命令、环境、退出码、日志、源码冻结、原始输出及独立读者。288 组输出的 576 个整区间参考/误差公式和 9216 个盒角点、时差端点及正负三次余项检查通过；Fraction 独立重算最大向外多余量约 1.323e-15。另有非对齐绝对时钟、零 J、谐波解析真值、非法输入和舍入模式测试。哈希有效但误差区间改错的负例被读者在数学包含检查处拒绝（预期 exit 1），保留在 `build/contact_current_state_taylor_negative_20261019`。

首次编译 exit 2 原因为同一行多个 GTest 异常断言生成重复标签；失败日志和当时源码保留，修正仅拆分测试宏。后续构建、3 组独立标量相关测试、10 组/90 个耦合 GTest 均 exit 0。90 个包含原 83 个及新增 7 个，实际清单在 coupled_test_inventory.json。独立源码副本按相同依赖重新构建并测试，288 行输出逐字节同原；源码与原始数据均实际写出、fsync、重读核 SHA。

复现前提仍为 C++17、CMake>=3.16、GTest；本标量模块无需 HPIPM。新目录构建命令：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_native_continuous_offline -B build/taylor_kernel_replay -DCMAKE_BUILD_TYPE=Release
cmake --build build/taylor_kernel_replay -j 2
ctest --test-dir build/taylor_kernel_replay --output-on-failure
build/taylor_kernel_replay/export_current_state_taylor
```

原始协议绑定标量模块当时的源码；后续源接线会修改共享头文件，核验旧证据须使用冻结副本。已实际以 `build/contact_current_state_taylor_20261019/replay/repo` 为源码根，在其中 `build/kernel_independent_replay` 复制协议、kernel_raw.txt 和 kernel_native_wrapper.json，用该副本的 verify_current_state_taylor.py 再次核验，exit 0。继续复现时在该冻结源码根的 `build/` 下使用新目录，报告排他创建，不能覆盖原证据。完整源接线按另一协议另验；本报告不是窗口、controller、完整耗时或接触证明。原六份 dirty 文件、HEAD 和空暂存区保持。
