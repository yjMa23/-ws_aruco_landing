# 完整P事务内核：实施与合成验证合同

2026-10-23，943c8a1之后、内核代码之前。继承冻结CONTACT_PERSISTENT_DUAL_LP及CANONICAL_CERTIFICATE数学，原14项API运行/旧FAIL不重跑。本补充只授权正式test-only内核及合成测试；实际120/2182须在driver/独立读者与隔离验证完成后另冻，不能因本测试通过提前运行。

## 落点与事务边界

`test/contact_persistent_dual_lp_offline/transaction.hpp/.cpp`只复用原Problem值类型及Interval算子，不链接旧Session/HPIPM/QR/exact发现。每个Transaction对应调用者完整key及坐标身份，支持与phase分别懒建原生对象。`synchronize(P,revision,coordinates,deadline)`要求revision严格增加、输入完整有限、n为2/7、物理行不超过2048；改变coordinates/n/任何既有A位或行缩短均重建，两者同A或完整前缀追加才复用状态，全部原b更新为当前目标。box列不移动，新增physical列在其后；canonical映射每版一一覆盖。每版问题拥有副本，旧result不存入事务，不消费旧乘子。

deadline为调用者给定的steady_clock绝对时点；更新、构造、solve、读取、原全行数值核和向外认证之后均重核期限，记录实际耗时。任何部分更新/分配/API/回调失败或过期使事务无效，下一次必须用更高revision重新同步；乱序同步同样拒绝并清失效状态。query携带当前revision，错版拒绝；精确零q无native调用，只给零上界，不伪称非空。最终有效上界不代表源或命令资格。

每非零q/phase实际solve，固定公开profile与ABI/版本核验，presolve关闭/quiet，其余getter逐项等于原e0227eed…28c1e7；单次计数<=100，callback在>=100请求abort、sticky期限/预算/错误，退出后重新检查status/计数/期限。raw w按canonical重排，任何负或非有限拒绝，原row dual有限；support保留原完整A顺序numeric<=1e−9、box及原Interval U。phase严格原P点或原向外S_I/D，否则UNKNOWN。原basis只保存公开get_basis输出与对应canonical列号供之后独立评价，不能作为内核替换证书。

CANONICAL合同中原输入的A/b/q位身份由输入值及setter/稳定列映射证明，并由原模型残差和全行numeric核约束发现结果；不能拿缩放后get_mat/get_rh回读作物理模型权威或一般n7逐bit逆变换保证。内核不需要逐query回读整矩阵，原成本范围仍须包括实际输入/同步、完整w读取/全行核/证书及必要输出；真实紧致性不由此豁免。

## 显式依赖与构建

沿用初始BUILD的Ubuntu22.04/GCC11.4/CMake3.22/Python3.10/GTest与lp-solve5.5.2.5-2build2匹配25头/动态库，不全局安装。CMake必须显式给头目录和动态库，核动态库SHA f7c840303366f87ea113c44a8aa1d3eaeca9eafbec72d716d9c84e25636c1576及头存在；实际25头/系统库闭包沿ABI收据核。编译C++17/O2、禁止fast-math和FMA contraction；检查FE_TONEAREST。预期target `persistent_dual_lp`及`persistent_dual_lp_test`：

```sh
cmake -S src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline -B build/contact_persistent_lp_core_20261023/native -DCMAKE_BUILD_TYPE=Release -DLPSOLVE_INCLUDE_DIR="$PWD/build/contact_persistent_lp_design_20261023/dependency/headers_prefix/usr/include/lpsolve" -DLPSOLVE_LIBRARY=/usr/lib/lp_solve/liblpsolve55.so
cmake --build build/contact_persistent_lp_core_20261023/native -j2
ctest --test-dir build/contact_persistent_lp_core_20261023/native --output-on-failure
```

等效隔离复制新模块及原Problem/Interval两个头到独占前缀，逐SHA后从复制源按相同显式依赖构建/测试；不依赖旧backend编译缓存。原系统库仍外置，不称干净机。原Python21回归继续通过。开发与隔离stdout/stderr/退出/SHA单独记录，不覆盖API包。

## 必须通过的合成验收

解析正负/scaled支持、n2与n7、重复及改q、真实b更新、box后追加、A位/coordinates改变重建、严格零q、完整P所有行/box、新revision结果身份；phase严格非空/空/UNKNOWN以及追加physical的S_I映射；raw负/微负/非有限、数值全行违反、区间溢出、错误shape/超资源/乱序/错版、期限到达及完成后过期拒绝、失败后更高revision重建。测试直接核守门对非OPTIMAL、>100和callback错误拒绝，不以修改profile/大物理模型制造实际门通过。合成结果不可推断实际数据tightness/450ms/80%/窗口/源50ms/完整离线goal；所有旧失败/初态/物理门与离线边界保持。
