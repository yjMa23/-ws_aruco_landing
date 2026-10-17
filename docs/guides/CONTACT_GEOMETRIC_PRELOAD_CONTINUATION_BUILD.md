# 测量几何预载续控构建

先读CONTACT_GEOMETRIC_PRELOAD_CONTINUATION，RUN=build/contact_geometric_preload_20261016。无新依赖，沿用父GCC11/C++17/Eigen/GTest、固定acados/OSQP/OsqpEigen、NumPy/PyYAML。先核父索引4a678340f3faa0815cc80fdba783f8297c1243c050b9e07b4840ae5198afc488、129档案与独立恢复/重放；父独立review需用review_evidence_event_budget_corrected.py保留原1e−10事件数学预算（首触独立差5.68e−13），原错误硬相等review FAIL保留。

实现前保存父source manifest/索引、待改Trace与独立读者；冻结父完整FAIL第一个几何触发输入及preregistration。新test/contact_geometric_preload_offline中加入请求函数、单测、生成器与CMake；复用父两个生成器，原common/生成器/生产源码不改。Trace只增默认false的policy证据参数，旧JSON字节不变；新入口记录GEOMETRIC_PRELOAD_CONTINUATION与preload_latched。独立Python从原测量/预测/几何逐采用重算，不从CPP锁存复制决策。

固定OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、TMPDIR=/run/user/1000、PYTHONDONTWRITEBYTECODE=1。从父configure继承全部-D选项，改变-S/-B/runtime至新路径，CONTINUE_AFTER_RECOVERY=OFF。两个空目录构建新geometric、父physical、旧actual、原math/clock目标；先运行反例与边界单测。完整controller与构建/压缩/数学大重放互斥，不污染完整50ms周期测量。使用父run_actual.py独立新输出目录分别运行旧/父控制回归及新完整5m任务；原finish的旧Tc门仍保留FAIL，新物理合同独立后评价。

验证旧完整轨迹/原600forecast与所有请求、actual previous/有序history和原截止点身份；新触发前实际物理/采用须同父。两新实际轨迹逐物理字节/采用同一，差异只允许真实计时/测试元数据。全部case依父seal_case_chunked.py/restore_case.py完整封存并全成员fsync/重读恢复；当前独立读者重积分全13D物理/能量/动量/事件和新控制律。原冻结数学/时间/窗口/控制测试与完整clock回归；按AGENTS另外固定VRX/solver的隔离colcon build/test/test-result，不能以package tests代替新ROS-free目标。

交付当前源码/二进制/依赖、输入/命令/env/退出/log/SHA、独立实际重放、完整mean/P95/P99/max/deadline和新旧冲击/反弹/驻留分类；同步SYSTEM/NEXT/README/OPERATIONS/HANDOFF。所有旧新FAIL和原dirty/staged/冻结baseline保护，不stage/commit/push。不改变原接触物理、旧Tc/39/42、100ms/1s/.1N或新物理窗口；连续正证书未完成仍GOAL ACTIVE。

封存脚本RUN/seal_case.py复制父seal_case_chunked.py的完整成员base+delta/4MiB真实写出-fsync-重读逻辑，仅将本轮新档案压缩preset从9改为6以减少重复JSON压缩耗时；原档案字节不变。逻辑manifest逐完整成员SHA和全量同时恢复仍是验收依据，不能只核压缩文件或成员前缀。
