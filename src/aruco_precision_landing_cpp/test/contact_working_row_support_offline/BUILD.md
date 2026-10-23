# 固定工作行支持六方向小屏构建

先读docs/theory/CONTACT_WORKING_ROW_SUPPORT.md。新目录仅普通C++17 producer、固定输入准备、独立读者与测试；不改生产source/旧solver或已冻结模块，不创建可配置求解框架。

数据流：原275完整models/matrices+原当前193 raw row IDs+point方向/协议 → 固定六输入（不含旧λ/primal/下界） → 一次受限LP/必要一次全问题fallback → raw/映射/全行数值筛选/向外U/完整成本 → 独立原exact witness全行Fraction核及紧致性。独立评测参考文件只给reader，不给producer；所有必要输入/依赖/源码/ELF/命令SHA在执行前冻结。

依赖复用原native_support/fixed_leaf/native_forest及OpenSSL矩阵hash、nlohmann_json3.10.5、Eigen3.4、GTest1.11、现有HPIPM/BLASFEO私有前缀；不安装或升级。使用Release、C++17、-O2 -fno-fast-math -ffp-contract=off，HPIPM profile原ROBUST100/tol1e-9保持。现有私有prefix来自build/contact_lossless_proof_source_20261019/frozen_source/repo/vendor/acados；运行显式LD_LIBRARY_PATH为其lib，HPIPM SHA dd5db38c0066b727e06eb3e1b43f7e34a4f995f865d2b40f86c8504557126bf1，BLASFEO SHA9c3e3365a6ae952069e1d17af46e5d35430657f17d18c4583d917170893e9426。

隔离构建完整命令（在另存的冻结小源码树中执行，所有占位参数须在运行协议绑定具体值）：

```sh
cmake -S SOURCE/contact_working_row_support_offline -B NATIVE \
  -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX=PINNED_PREFIX
cmake --build NATIVE -j2
ctest --test-dir NATIVE --output-on-failure
```

producer固定--work和--full模式，均按axis0..5六输入有序处理，结束合同严格6；非法模式/缺失/乱序/错版本/非有限/非法行ID必须非零退出并保留前缀。--work拒绝一次受限结果才现场full fallback；--full仅同原问题一次control求解。每条完整原始status/iterations/primal/dual、seed映射、numeric筛选、非负拒绝原因、bound和阶段成本均保留，完整结束摘要固定H0/source=false。

输出主目录build/contact_working_row_support_20261023：实现前理论/protocol、精确输入提取来源/计数/SHA、隔离源和私有依赖绑定、构建测试命令/退出/log、首次六work原始输出/所有失败、独立数学报告；仅六数学通过才执行固定三对full/work成本，保留所有输出和outer close/fsync。独立读者成功不等于source时限成功。源码/输入/失败不覆盖；新的输出路径须不存在。

验收量化：完整行/seed/版本/时钟/方向绑定6/6，raw非负与独立gap≤1e-7·max(1,|L|)6/6；必要fallback完整保留且成本不减免；数学全通过后3对outer各work≤80%full。失败即停止该固定候选，无参数/precision/seed搜索或正式cal/test。原连续160ms/假定50ms剩110ms及当前源288ms后0不由六点更新；完整3850和因果控制资格另冻另验。

构建/测试全部普通离线进程，复用原依赖的相关GTest覆盖旧源数值接口；交付需实际隔离重建/测试及证据恢复，系统依赖外置边界明确。本屏不执行全仓colcon/SITL/在线，最终全仓与完整离线闭环仍待验收。
