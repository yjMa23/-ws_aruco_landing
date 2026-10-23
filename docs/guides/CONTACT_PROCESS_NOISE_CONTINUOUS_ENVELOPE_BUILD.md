# 过程噪声连续条件包络构建

先完成对应reference，再实现新test/contact_process_noise_envelope_offline；不修改当前184源、58运行库、读者9文件、protocol/binaries/artifact。当前4个并行病例继续运行；新增编译每次-j1，避免占满6个物理核。新增代码仅依赖已有C++17/Eigen/GTest及原Singer内核，不安装依赖；两个独立新CMake构建仅find_package(Eigen3/GTest)，直接include原Singer与包include目录，不实例化或链接Producer/控制器；不重复构建其传递控制后端，输出在build/contact_process_noise_envelope_20261018，TMPDIR同RUN/tmp，数值线程均1。

从封存artifact逐binary64生成201球表，记录原artifact/protocolSHA和生成器源码。新CMake、头文件、GTest、完整导出器和独立Python读者均在新模块；不修改旧flow/guard或注册旧身份。外层命令用原run.py的完整副本在新RUN记录argv/env/退出/日志/SHA。输入固定现有development_export_primary_final/coarse.bin和frame_meta.csv（五scene3005帧，事前核原producer与已封存SHA），不新增sensor样本。

每帧记录valid/support/拒绝原因/H0、201原锚、200中点的mean及四球、200全cell运动判决、输入读取/构造/输出/记录的全部耗时样本。新增小单测覆盖边界/最后格/非交换旋转；独立Python用scipy.linalg.expm与Rotation从原21锚重算，禁止读取C++结果反推参考。两实际构建数字输出须相同；完整理论仅在固定全运动假设下成立，真实域解析资格及新tuple登记留到固定500+raw500通过后另行完成。

封存新源码/配置/ELF/输入与输出（大文件分完整episode或合理小于64MB的literal），实际写出/fsync/重读SHA后从恢复副本独立重放。保留初次操作/编译/数值FAIL；不覆盖旧档案、失败输入、dirty或原baseline，不stage/commit/push。完整colcon不因test-only新target而重复；原全工作区ENOSPC拒绝保持，相关冻结源测试仅对本模块依赖的精确snapshot执行。验收不扩张至controller/plant/未见/非对齐/像素上游或50ms完整周期。
