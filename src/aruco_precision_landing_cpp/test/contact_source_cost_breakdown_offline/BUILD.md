# 固定251帧成本诊断构建合同

先读 docs/theory/CONTACT_SOURCE_COST_BREAKDOWN.md。此目录只提供隔离源码侧账生成器、计时头、collector和独立读者/测试；生产模块保持不变。

输入源：build/contact_lossless_proof_source_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test。依赖沿原CMake链与该冻结源的vendor/acados私有HPIPM/BLASFEO，Release、C++17，原 -O2 -fno-fast-math -ffp-contract=off。使用系统已装Eigen、JSON、OpenSSL、GTest，不安装或替换依赖，不依赖旧obj。HPIPM SHA dd5db38c0066b727e06eb3e1b43f7e34a4f995f865d2b40f86c8504557126bf1；BLASFEO SHA 9c3e3365a6ae952069e1d17af46e5d35430657f17d18c4583d917170893e9426。

输出在build/contact_source_cost_breakdown_20261023内：独立source副本、control/profile构建、251输入、运行前协议、全部CBOR wire压缩原件、decoded字面、native侧账、父侧账、外层wall回执、逐帧CSV、独立报告与命令/退出/测试日志。不得改写旧ELF和证据。磁盘不足保留前缀并失败，不清理证据。

顺序：冻结理论与原源清单 → 生成副本及唯一EOF变更/计时覆盖清单 → 构建同一副本的计时关闭/开启版本与原converter → 单元/异常测试 → 冻结ELF/工具/输入 → 依次运行control251和profile251 → 用原converter离线解码 → 独立逐条对照与全部成本账目核验 → 确定一个实测瓶颈并同步当前文档。

分项计时以独立侧账形式存在。关闭/开启版本均保留原wire及完整251摘要，不改变proof节奏。测试250/252 EOF允许用无观测小流触发结束合同，乱序/非有限/重复时钟可早停，失败原输出及stderr保留。计时开关只控制侧账，不控制物理逻辑。

每条实际构建/执行命令与环境写入证据，不提供假定可用的旧二进制命令。全量repo/colcon验证与新源实际闭环资格仍未由此覆盖；不运行SITL/Gazebo。
