# 批内点单case LLT失败诊断合同与构建

2026-10-24，9a03766之后、诊断代码之前。仅按NEXT处理旧失败case0，最多一次原完整P/同20q/同profile的诊断调用，不重跑六模型120、不修改已STOP结果或任何支持/物理/时间门。没有支持候选推广、完整battery/source/caltest/窗口/控制执行。此诊断允许的计算不构成新性能实验。

## 固定输入与不变项

唯一输入是原`build/contact_primal_stream_20261023/inputs/screen.jsonl`的第一条原literal（case0/model0、frame193、origin/current_time1009.65、reference1000、原key/spec/rhs_revision/完整A/b及20个q）。先核完整文件SHA52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec，并核旧完整输出SHAffa6767140e2e8cb0d76a809d93d21aad35b72a1909f4a36a72d3bb3c57a5bcf中同case的input_literal相同、reason=LLT_FAILURE。只投影这条原输入，不删或改原件。

数值源固定9a03766的`batch.cpp` SHAa2ddafe6becd1ba91d77730357c0dafa672856d715b0d55a55ea0cc9d9fe6e61，原头/两个旧头、Eigen3.4.0、GCC11/Release O2、FE_TONEAREST、no-fast-math及ffp-contract=off不变。步数60、0.995、缩放、阈值、方向顺序、矩阵表达式及旧异常路径不变。

`instrument.py`只在build生成原源的诊断副本：添加独立序列化helper，并在已返回LLT失败的分支、原need抛异常之前写一次快照。逆变换须逐字节得到原源，原数值代码不修改。额外记录只发生在失败之后，不改变此前算术表达式；不声称编译后机器码或旧未记录的迭代前缀逐bit相同。原模块和所有旧ELF不改。

快照包含lane/iteration、q、原与数值准备G/h/rho、x/s/w/c、实际diagonal=w/s、H、factor.matrixLLT、r_p/r_d、失败info、舍入环境。有限数按binary64 round-trip写JSON，NaN/±Inf用明确字符串，不能默认null或裁剪。stdout保留单case结果/输入literal/reason，stderr仅一份失败trace。任何无快照/错身份/无失败或期限终止均诊断未定，不更换输入/profile重试。

## 独立理论核验

独立Python读者只用标准库Fraction/struct/math。逐bit重建原完整P+固定单位盒、rho/g/h、q/c和版本时钟；核x/s/w、diagonal及实际失败矩阵身份，s/w必须正有限。对n=2原case，记D为已记录的浮点比值（仍当精确有理常数），H*=Gᵀdiag(D)G。完整盒行及正D可证明H*严格正定；也逐有理重算H*与det验证。若比值下溢/非有限，单独报告，不伪称有效正定矩阵。

Eigen只消费下三角，记录H的有效对称矩阵为[[H00,H10],[H10,H11]]，上/下非对称差另外保留。用精确有理det与H*对照：H* SPD而实际H非SPD证明矩阵形成舍入丢失正定性；若实际H仍SPD但实际2×2浮点第二pivot≤0，则证明分解舍入失效。按本机Eigen LLT.h的size<32 unblocked顺序核L00=sqrt(H00)、L10=H10/L00、pivot=H11−L10²及已记录factor相应元素，不能把未写回的第二对角误认为pivot。若这些都不解释info，则报告未定，不能编造条件数根因。

对有理H*正定时才给κ下/上界 trace(H*)²/(4det(H*)) ≤ κ₂(H*) ≤ trace(H*)²/det(H*)；它是准备后、浮点D当精确值的Gram矩阵，不是原未缩放LP或旧未记录矩阵的测量。r_p/r_d另外用精确表达式及γ_k=k·2⁻⁵³/(1−k·2⁻⁵³)、绝对项和/次正规误差界核状态一致性，不用事后容差。该核验只定位数值失败，不产生物理不可行结论或可采用支持。

## 构建、测试、执行与停止

新增test-only `contact_batch_interior_diagnostic_offline`，不链接旧数值库，只编译本次生成副本与单case driver。依赖继承系统Eigen3.4.0/nlohmann_json3.10.5/Python3.10.12/CMake3.22/GCC11，无下载/新依赖、无ROS/GPU/GT。CMake以原模块为include源，并记录全部实际头/ELF/动态库SHA。

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_batch_interior_diagnostic_offline -B build/contact_batch_interior_diagnostic_20261024/development -DCMAKE_BUILD_TYPE=Release
cmake --build build/contact_batch_interior_diagnostic_20261024/development -j2
ctest --test-dir build/contact_batch_interior_diagnostic_20261024/development --output-on-failure
```

先测试生成器逆变换/错源/重复anchor拒绝、合成SPD/舍入奇异/分解抵消、非有限/缺字段/矩阵/状态篡改；复制源和原数值依赖头到空树构建验证。单case driver只接受case0/20q及EOF，错scope/非有限/乱序/多输入拒绝；测试只用解析toy。原13 GTest/32 Python保持，新增诊断不改共享代码。

全部通过后才冻理论/实现/原输入投影/旧raw/ELF/头/实际ldd及工具。实际调用前独占写attempt记录，既有attempt存在便拒绝再执行。单case deadline仍是读取起50ms；父outer含input/output open、spawn/wait、实际输出flush/close/fsync，另报评价耗时。即便快也不构成25ms筛选或完整source50ms。实际最迟首个LLT失败写快照后即沿旧异常返回，单case成功/失败均不追加。

独立读者必须核所有冻结身份、至少一个且仅一个trace以及原P，定位只限本次观测。若未复现或不足定因，保留不确定性与全部失败，不追加实际调用、参数或矩阵搜索。若机制明确，先写能规避已证结构问题、区分支持与非空证明、并同时降低完整因果/必要证明成本的新理论/BUILD再实现；不能简单换LLT/profile或放宽严格点来翻案。

原约束/噪声/频率/先验/初态/30s/5mm/Tc100/39或42/NMPC/接触合同和所有旧STOP保持；H0/source/adoptable/fullgoal=false。仅离线，无SITL/Gazebo/在线接管/实机/Land/Disarm。
