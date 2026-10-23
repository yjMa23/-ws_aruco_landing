# 增量半空间基础重放

原RUN为build/contact_incremental_halfspace_20261019，不能覆盖或重启原作业。original_reference.tar.xz按original_manifest.json的SHA/字节/mode核验，解到全新空目录；verified_lifecycle.tar.xz按其manifest再叠加，最后叠加completion_receipts.tar.xz。只允许manifest内普通文件，拒绝绝对路径和..，逐文件写出/fsync/重读核SHA。actual_restore收据及restored_proofs给出真实冷恢复事实。

ROOT是恢复目录repo。它含实际原3005观测、20原prefix输入、完整消费输入/全部原始输出、旧16080回归的原fixtures与raw、当时新旧Session源码、及vendor/acados下实际HPIPM/BLASFEO headers/libraries。父更上游证明仍按原CONTACT_HYBRID_HALFSPACE_SUPPORT_REPLAY和CONTACT_RETAINED_HALFSPACE_REPLAY；本包不冒充全部旧LP证明重算。

工具链toolchain.json记录GCC11.4.0、CMake3.22.1、Python3.10.12、GTest1.11.0-3、NumPy1.21.5/SciPy1.8.0/mpmath1.3.0；另外Eigen3.4.0系统头与原环境一致。Ubuntu22.04缺包时安装g++ cmake libgtest-dev libeigen3-dev python3-numpy python3-scipy；隔离Python环境安装mpmath==1.3.0。编译器/库不同需重新验证，不能沿用原耗时。全部固定vendor文件SHA在vendor_dependency_freeze.json；无需连接网络或原acados路径。

在ROOT新建全新RUN/tmp，复制原RUN/protocol_before_code.json，设置PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=RUN/tmp、LD_LIBRARY_PATH=ROOT/vendor/acados/lib，PREFIX=ROOT/vendor/acados。按BUILD说明配置/构建/CTest（29 C++），执行4 Python unittest、make_inputs.py --run RUN。先核原implementation_freeze所有源码SHA，再以新export_incremental二进制SHA写新RUN/implementation_freeze.json，原冻结保留作来源。执行run_export.py --run RUN --regression，再执行无--regression版本。冻结inputs/frames.json、frames.txt、native_raw.jsonl.xz、verified_input_receipt.json SHA至RUN/output_freeze.json，然后verify_incremental.py --run RUN。期望16080非时间回归同一、3005帧/27384面/2160支持/10重捕获和全部数学通过；非时间8170记录同原。

完整实际冷步骤在原RUN/archive_replay.py，仅作步骤参考，不能在原RUN再次调用open-x封存。原/冷命令、环境、退出、log完整在*.command.json/*.exit.json，源码身份按implementation_freeze核验。metadata把冷逻辑路径叠加为ROOT/build/contact_incremental_halfspace_cold_20261019，原实际冷目录在RUN/restored/repo/build中。

原/冷每个底层时钟、wrapper和已完成监督job原始样本在complete_timing_samples.csv.xz；各层重叠，不可相加冒充完整周期。20个重查询帧另统计mean/P95/P99/max/50ms miss。当前根叶宽界不是5mm窗口源，H0；后续完整森林/真实相对状态/执行资格与全任务时限不在本交付范围。
