# 可认证等价行筛选构建与一次开发筛选

先读CONTACT_CERTIFIED_ROW_EQUIVALENCE理论及SYSTEM §14.134。此说明先于实现；旧方法STOP不改。本步只有原矩阵→固定栈蕴含图→独立Fraction验证及工作量/完整计时，不求LP/QR/NNLS或新窗口。

## 落点与依赖

新test-only目录`src/aruco_precision_landing_cpp/test/contact_equivalent_rows_offline`，不改生产节点/共享旧源。最小文件为rows.hpp/.cpp、rows_test.cpp、row_probe.cpp、verify_rows.py及对应单元。复用原native_support的Problem类型和joint_strip Interval。C++17、Eigen3.4、json3.10.5、OpenSSL3、GTest1.11、固定HPIPM/BLASFEO沿用现有已封存依赖；本模块不链接/调用solver实现，只需Problem头类型，若可直接拥有最小a/b视图则避免无关链接。Python3.10标准库Fraction独立读者，不加依赖或安装。GCC11.4/CMake3.22.1、Release/-O2/-fno-fast-math/-ffp-contract=off，最近舍入。实际版本/命令/ELF/源与系统库SHA在执行前收据绑定。

输入仍为已资格83MB原电池SHA6708c64e…1edce1b12和身份报告d655a469…2f895。case的完整A/b、spec.scale、原标识/时钟/queries/literal全部只读，不生成另一套物理模型，不借旧raw或支持点。driver按原2182顺序验证所有kind/count，原帧、版本、矩阵SHA及每行literal绑定，不过滤或重排。所有不符合固定pair/键谓词的原行保留（包括不匹配的先验/extra/显式box）；符合谓词的行正确性不依赖语义标签，只有完整蕴含证成才可退出scan。原hard implicitbox永久保留，完整原A/b永不删除。

构图结果逐case输出：原literal SHA/原完整matrix SHA、key/kind/frame/revision、候选行对及实际键、每个实际三行尝试的原ID/theta/beta/全部Interval残差/T/accepted/reason/pop_order、保留原ID列表、构图总耗时、必要编码/flush侧账。输出时不重复完整A/b，独立读者从绑定的原input定位；不能丢成功或失败尝试。summary核2182/1088/15340原数量、各帧及phase/coefficient/current/future的W/W'和构图总时长；H0/不可采用。父wrapper包括读取/hash/初始化/所有构图/全部必要输出/close/fsync/exit，原工具异常/超时前缀保留。

## 实现、测试与冻结

实现前独立核理论与门；实现先合成测试：精确可删除和不可删除、非线性残差、负号、相邻pair不匹配/重复键/奇数尾、首末保留、多层DAG、theta量化精确和1、极端差/非有限/overflow、RHS收紧使旧蕴含失效、同坐标不同版本不可借。覆盖n=2/7与坏n/shape、最近舍入拒绝。读者必须用独立Fraction及标准库nextafter逐步区间重放而非复用producer：不仅核成功证书，还核accepted当且仅当固定T.hi≤b_i、失败reason、每次栈转移/试验覆盖和最终保留集。构造篡改accepted/行ID/权重/残差/矩阵/版本/行覆盖、乱序/截断/多余/非有限与既有文件输出的拒绝。全部2182组（包括43同矩阵重复组）、0方向和phase义务都按原数量计入W，不去重或删慢组。

```sh
cmake -S SOURCE/contact_equivalent_rows_offline -B NATIVE -DCMAKE_BUILD_TYPE=Release
cmake --build NATIVE -j2
ctest --test-dir NATIVE --output-on-failure
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest discover \
  -s SOURCE/contact_equivalent_rows_offline -p 'test_*.py' -v
```

具体target、CLI及冻结收据命令在实现后、实际数据执行前补齐。先纯合成通过再freeze实际所有源/headers/ELF/读者/tests/输入及身份SHA；仅一次完整2182构图。核对原物理身份与全部Fraction蕴含，cold100和193分别W'≤.2W、六kind各至少半数全stored行压缩、构图业务≤20ms/10ms，完整outer另报；任何一项FAIL停止，不试选行/顺序/权重/计时参数。首次计时失败保留，不能说只证明核快。

通过本门也只允许按新联合方法理论继续，不能接完整源或正式cal/test。其原非负支持紧致性、完整窗口、完整50ms与实际闭环门见理论，均未通过。不修改旧协议/失败，不从原数据重新挑未见样本。交付需源码隔离构建/测试、证据独占封存与实际恢复逐SHA/size/mode/fsync重读；大型证据留build，不进入git。只精准本地提交相关源码/docs/小夹具，不push或清理证据。
