# 平方根联合支持：原120数学通过，完整成本失败后停止

2026-10-24，基于a8319c7，RUN=`build/contact_square_root_joint_support_20261024`。本候选**STOP**。仅test-only，不修改共享预测源、controller、plant或真实状态。全部原A/b/单位盒、q、观测/reference/current/origin/revision、噪声、频率、物理先验及原门保持。未接完整源或运行新完整battery/窗口/cal/test。算法成本失败不证明物理不可行。

## 实现及前置验证

代码前理论、BUILD、实现补充、probe合同及筛选合同均先冻结。完整加权G用Householder QR，不形成Gram或Gᵀt，不选约束子集、不用旧QR支持基/逆/旧λ；原始—对偶迭代的60步、0.995步长、σ/rho/起点保持。平方根反射坐标同时解两rhs并重建dual方向。canonical λ仍为原始w·rho，未经截负。原完整P逐行Interval核B/C/U；raw仍须原numeric≤1e−9。同P严格点池/严格中心可给非空和下界，必要时以精确实数(1−τ)raw+τcenter给可行下界，不将rounded混合点或中心替换实际UAV状态。原运行时gap≤1e−9同尺度不变。

首次构建有两处实现错误：批核遗留的三行旧循环片段，以及同一行两个GTest EXPECT_THROW产生重复标签。原源码、失败编译/未运行测试日志均保留在`first_compile_failure`；仅修拼接/测试排版，不调整数值profile。另补零行模型期限与运行中舍入环境检查。前置24 GTest、19 Python（11读者+8合成screen driver）、8单线性probe进程检查开发/等效隔离均通过。8解析请求22支持、6下界分支、4非零残差Newton例的独立Fraction逐原P/box/KKT通过。错版/乱序/过期/非法方向/非有限/求解失败、更高revision恢复、缺失/多余输入和输出失败均覆盖。真实筛选后加入4只读已见投影回归，最终26 GTest/23 Python两树通过（另加实际数值失败→更高revision恢复），不重复真实LP或真实线性步。

最终审查另以合成用例复现SSE单独改舍入、x87仍nearest时漏拒：原0x8040 mask只含FTZ/DAZ，五个入口均未抛异常，失败日志保留`pre_rounding_guard_fix/reproduction.log`。随后仅将两个cpp四处环境mask收紧为0xe040，补检查MXCSR舍入位，算法/数值profile/门不变；开发/隔离最终26 GTest/23 Python、8进程边界及全解析数学重验通过。原真实LP和单线性步**不再运行**，旧原源/ELF与成本FAIL不回填。新guard不作为实际物理筛选或源验收。原两个cpp及测试版本保留；原screen ELF在隔离按原源重建，核字节SHA与运行前freeze完全一致后保留，无执行/新LP，不能称提前复制。

## 原Gram失败快照仅一次affine线性步

原case0/lane10/iteration27，350×2准备G及原s/w/rp/rd保持，rc为原binary64 s*w。只求一次线性方向，**LP迭代0**；不是重跑旧case0诊断/LP。输入、源/编译头/ELF/实际ldd、理论/BUILD先冻，native0，parent outer4.365293ms（含实际输出/fsync），非源性能验收。独立Fraction使用原精确w/s而非rounded平方根比值，消元/三块KKT尺度化误差依次：

- 消元：1.371605449584446e−20。
- primal：1.794965795147522e−31。
- dual：1.1931968005885326e−19。
- complementarity：2.4354031532390476e−34。

全部≤原1e−12；复制源只读同raw报告逐字节一致，SHA b8468b239f77de20bcc3383331e60609c6a06158dd596dd21071b12aa221fbd5。stdout53667B/SHA f80d85d5d8a22bd527e9b1d34ae2e4cc9440f61749dab539ec69d7d54112cd95。已见13648B回归夹具保留输入/方向，原trace从不可变旧诊断夹具取得，不另求线性方向。

## 仅一次原六模型120筛选

前置门全部通过后，另冻SCREEN、新driver/读者/源码/ELF/实际编译头和库、原screen SHA52e3d822…1bcec、固定L SHA408e55fc…74456。固定120个独立L逐原完整P+box重核，**零新评价LP**，不进入producer。原模型0/1/78/96/107/268×20，114非零+6零，120全部返回/接纳、6批及各case50ms全部通过。114非零的原canonical乘子非负、完整残差U、原raw numeric门、原运行时下界/gap及独立固定L≤1e−7同尺度均过。最大固定L gap8.79536107946543e−10；86 POINT/28 MIX/6零方向NONE。严格见证是归一化模型系数，非实际UAV状态。

| model | math（ms） | 到结果flush（ms） | 合格支持 |
|---|---:|---:|---:|
| 0 | 4.546103 | 6.120654 | 20 |
| 1 | 4.183024 | 5.611692 | 20 |
| 78 | 12.254410 | 14.748246 | 20 |
| 96 | 4.636381 | 5.985742 | 20 |
| 107 | 13.785750 | 16.205077 | 20 |
| 268 | 12.056723 | 14.448846 | 20 |

native exit0，但资格driver/独立读者exit1：完整parent outer **66.794145ms >25ms，STOP**。math合计**51.462391ms**（同步准备+全部批求解/认证/见证/构造），即该协议其余部分全部免费仍超25ms。剩余15.331754ms含parse、编码、输出、调度等，不能称全部IO，更不能把两段重复相加或当普适source耗时下界。parent从实际input/output open及spawn至子parse/全部数值/编码/flush/close/fsync/childexit，冻结hash/独立读者/收据另报。初始化/失败/慢帧不筛除；这只是固定静态筛选，**不是完整原因果源50ms**。

raw1320219B/SHA8979c08ff8874e964a49c50ad6eb0bf5585fa99903af46351df9f6e255bb2aea。开发和复制源独立报告同SHA58f38774154b782927b28ba723a1a5aba45f698f61ed271bc1b685864cc881c2，全部原L及120义务闭合，`pass_math=true/pass_cost=false/pass_screen=false`。输入/源/库执行前后核同一。56696B小型夹具保留四原P/方向、原raw/λ/见证/固定L及真实成本收据，不替代外置全部raw，也不是新的未见测试。

随后只读计数、无新数值调用：114个非零方向共**1387次当次QR、2774个Newton rhs**，最终证书至少114次；依据为每个实际最终iteration及固定每步一次分解/两rhs代码。没有凭空分配各stage墙钟、称QR占多少百分比，或把计数当50ms性能证明。下一工作必须减少完整必要工作的重复，而非只缩小输出或调整该固定profile重试。

按AGENTS另做新build/install/log三包colcon，build/test/test-result均0，791 tests/0 errors/0 failures/0 skipped。14份现成VRX资产先按固定Git tree/blob核同一再复制，固定ROS/传感器/OSQP前缀，不启动任何节点；原共享源码及其安全门未改。此全仓结果不能替代新standalone测试。

## 能力边界

未重算本候选的完整连续窗口或延迟后长度，因此**不得宣称窗口改善/当前可达/可采用**。原110ms窗减假定50ms仅60ms不够Tc100ms；此前另有160ms理想窗/假定50ms后110ms是旧证据，旧实际source第193帧288.105586ms后可用0。不能把本次静态66.794145ms作为新source时钟去扣旧窗，或把已见6模型数学通过外推全部275模型/2182组/1088phase/15340支持。

源init/update/长失效重捕获、因果phase→旧P coeff4→cap/product/RHS→新P current6/future14、连续包络/全部支持/必要编码和实际发布≤50ms仍未验收。原初态约5m、30s、5mm必要半径、Tc100ms、39或42约束及NMPC门不改；真实发布/交接/采用/当前可达、命令驱动plant接触/反弹/连续驻留恢复、独立未见controller/失配非对齐/五场景公平全未完成。超时/陈旧/无效不授命令，不能以长期WAIT或安全退出代替降落。所有旧STOP/失败/原输入/冻结baseline保持，不启动SITL/Gazebo/在线/实机/Land/Disarm。唯一当前入口NEXT。
