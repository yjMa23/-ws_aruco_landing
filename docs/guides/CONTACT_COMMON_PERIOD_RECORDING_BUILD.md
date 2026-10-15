# 共同任务完整周期记录：构建和验收

2026-10-13，实现前登记。先按[契约](../reference/CONTACT_COMMON_PERIOD_RECORDING.md)冻结原48 configure/input/physics，最小改动是 `test/contact_common_mission_offline/contact_common_mission_test.cpp` 与其CMake默认OFF recorder选项，新增仅test内使用的 `common_period_recording.hpp`、三个精准单测和独立周期审核脚本。保留当前purpose/proof/epoch/feedback尾默认参数、observed恢复分支、reentry两次Tc分支与原core/baseline。record对象只保存每tick布尔值/第一次elapsed和原event输出，没有controller/owner/plant引用。

使用同原GCC11.4/C++17、CMake3.22、GTest、Python3.10、Eigen、原OSQP/OsqpEigen、PX4 native、acados/HPIPM/BLASFEO和已有FULL generated库，不安装依赖。冻结当前完整source/config与真实编译依赖SHA，新的可执行build/raw在 `/dev/shm`；实际采样期间不并发压缩/构建/重数学。旧archive及FAIL不改，只有已经逐成员恢复验证的本轮RAM重复缓存可以协调回收。

先复用原 `configure.result.json` 实际argv，将source/package/build指向新的冻结snapshot与新空build，把continue/delayed明确OFF、增加 `-DCONTACT_COMMON_RECORD_TERMINATION_PERIODS=ON`。保持其余全部flags和数学参数。单线程构建新 `contact_common_mission_test`，直接运行原capture与48共同任务filter，记录env/exit/log/SHA。独立Python直接运行原共同任务reference（原command-boundary/slew-recovery/general-opportunities选项），避免CTest fixture重新采样；新增独立周期脚本逐tick核一次event/完整覆盖和50ms统计。

所有actual/independent结果和失败保留；逐字节与旧48比较以界定记录与physics是否一致，新增数据差异和timing完整封存。若运行产生新完整周期超时或数值失败，应报告实际FAIL与原请求，不以再次运行掩盖它。相关defaultOFF/reentry/observed接线回归只验证受影响接口，不能代替新48全实际+全独立。

原48持久source和trajectory可以从 `build/contact_seeded_history_common_20261012/restore_raw_cache.py` 指定原archive精确恢复。若存储不允许整份临时恢复，可逐成员流式与新文件比较SHA，差异完整保存并提供普通tar恢复映射；不改输入/输出字节，不创建自定义编码。
