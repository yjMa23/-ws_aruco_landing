# 静态连续能量驻留证书构建

RUN=build/contact_static_energy_dwell_20261016。先读同名理论与父CONTACT_NORMAL_SLEW_MPC_CONTINUATION索引/验证。仅新增test/contact_static_energy_dwell_offline普通C++17/GTest模块及独立Python Fraction/Decimal；复用已记录GCC11/CMake/Python3.10/NumPy，无新依赖，不接ROS/控制器，不修改原RHS/plant/39/42/quiet门。

实现前冻结父索引SHA、完整实际case manifest、输入/summary/steps/events SHA和最后101步（原首点/全部实际命令/误差预算）至RUN/preregistration.json、frozen_inputs.json；记录所有原FAIL与前源码身份。推导常量固定ρ=.10、δ=.1、时间预算1e−10、初值各分量2e−9，Ecap规则由原几何/力/阻尼公式计算，不是调参。所有输入来自封存原实际数据，先核全成员SHA与Git保护项。

新CMake -S该test目录 -B RUN/build及RUN/reproduce分别空目录，find_package GTest/Python3，-DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DFROZEN_DWELL_INPUT=RUN/frozen_inputs.json；只读生成器把同一输入写进header供两个实际求证测试；保存完整展开argv、编译/依赖/ELF SHA。不允许为了证明改变数据或原任务长度。环境OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、TMPDIR=/run/user/1000、PYTHONDONTWRITEBYTECODE=1。

C++新certificate.hpp/.cpp输入显式初态区间、模型、原足端、时间/命令范围与STATIC/zero-rate资格，输出每步区间/有符号原门/失败原因及固定域连续条件；无controller状态/控制副作用。interval算子不使用全局fenv状态；逐操作nextafter向外并检查有限/除零，精确零/平方可以专用收紧但必须独立核验。不得用点estimate代替输入球。

独立Python重新构建初态归一化旋转区间、全部能量/凸性/耗时和quiet界，以Fraction精确有理数、Decimal80 sqrt候选并精确平方确认，每个CPP输出区间须包含独立结果或直接核其有理不等式。新求证先实际失败反例/正输入，再两空目录结果逐字段同一；父数值步仅用于核对包络/输入身份，不用采样推出连续结论。若证书未闭合保留FAIL，不挑更晚/更安静区间或调Ecap。

完整父141档案不动；新小量数据优先HOME，不重复产生完整controller轨迹。引用父case/base+delta保留全量输入/执行，当前源及全输入逐SHA核验后只读使用；新证据与所用输入快照封存/fsync/完整恢复后独立读者重算。父物理源码、普通控制及原全部轨迹数值不变时复用父全量独立重积分资格，同时独立核固定域每条原状态和全部15550步/311命令数据身份；不能冒称新的controller/未见实验。

相关回归复用父已记录两个普通模块binary分别原30 C+++14 Python（新目录输出）；根3包复用父已隔离build/install前缀，另开本轮日志，source /opt/ros/humble/setup.bash与ws_sensor_combined/install/setup.bash后执行colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON、colcon test、colcon test-result --verbose，保留前缀/依赖及命令。不称新空目录package构建。任何真实controller计时须单独运行，不与上述构建/压缩/独立大重放并行。

每次输出均独占创建，不覆盖任何旧FAIL；保存完整细分界与mean/P95/P99/max只是评价器CPU成本，不能与原全周期时限混为一谈。同步理论/构建/validation/index/SYSTEM/NEXT/READMEs/OPERATIONS/HANDOFF，GOAL ACTIVE、landing_success=null、所有禁令与Git/GT边界保持。

新能量式只有矩形/对角模型，不需要Eigen；用std::array直接实现，无新增库。构建显式-fno-fast-math -ffp-contract=off，入口要求FE_TONEAREST且不改全局fenv；独立Fraction审核才赋予数学证据资格。

原首轮7项测试/求证留证后，测试入口再补certificate_timing.csv：同一case分别记录纯certify和包含JSON/stdout记录的墙钟，CSV自身写出在计时采样之后。该离线评价成本不进入生产controller，也不冒充完整上游周期或原3超时修复。公式/输入不改，两个最终空目录都核同一证书字节；首轮无细分计时binary/source留于before_timing。

模型入口审查后补原contacted历史显式资格：生成器直接从同一冻结原首行pre_contacted导出，未替换frozen_inputs或实际轨迹。false时拒绝使用postcontact耗散式；新增同一板下几何但未首触的负例。旧源码/binary在before_contact_history_guard，原正输入均已postcontact。两个现有空起始目录按原完整配置argv重新配置生成头、重新构建和新输出运行；原所有早期输出/输入封存保持。
