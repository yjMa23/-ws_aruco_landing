# 原生联合间隙收紧构建

先读CONTACT_NATIVE_GAP_TIGHTENING.md。新增test/contact_native_gap_offline及独立RUN；仅复用既有contact_uncertainty数学核心（deck_plane_geometry/contact_relative_state/terminal_nominal_model/contact_uncertainty_tightening四源）、Eigen3/GTest和已验joint_strip Interval。C++17/GCC11.4、CMake3.22、GTest1.11、Eigen3；Python3.10/NumPy1.21/SciPy1.8/mpmath1.3，均现有，不装库。CMake显式依赖，无ROS/solver/运行时发布；-O2 -fno-fast-math -ffp-contract=off。

顺序：先理论与本文件/父20资格及原39/42/几何SHA冻结→C++general state interval gap+普通异常/回归→抽父20的8020固定点（mean时钟偏移用原Interval而非猜PAD），独立核每个源cell/curve/球→冻结源码/实际输入→单进程原全量→独立80位区间所有gap和选界、固定扰动实际矩阵回归→literal实际恢复/新构建/冷全量/完整独立与相关旧测试→耗时账本/文档同步/git diff --check。

因HOME只余数MB，native build、raw与archive放在显式/var/tmp子目录，RUN中保留位置/SHA索引；不删除任何既有证据。原始reference数据只读；最终literal dereference收齐本模块实际输入/源码/原始结果，actual restore逐成员写出/fsync/重读。源码不硬编码用户目录，operational RUN脚本记录具体路径。冷重放自包含，不依赖原外置raw。TMPDIR=新RUN/tmp、PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1，完整argv/env/退出/log保留。

不修改保护中的guard/trajectory源码，不注册新proof/H，不改旧球/物理门、不生成控制/新cal/test或未见controller，不把8020构造姿态/5m拒绝当实际闭环。完整源时限、观测到真实接触和公平实验继续独立验收。
