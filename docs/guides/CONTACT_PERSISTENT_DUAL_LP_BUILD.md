# 持久对偶LP：依赖及实现前接口资格

与CONTACT_PERSISTENT_DUAL_LP理论一起先于新算法代码。新模块仅test-only standalone；不改共享预测源、控制器、NMPC或默认运行入口。先完成官方头、公开ABI与纯合成资格；未完成不得运行原120/2182电池或接源。当前原生库/官方接口只读报告分别为`build/contact_native_lp_interface_audit_20261023/native_lp_review.json`与`build/contact_native_lp_transaction_design_20261023/read_only_direct_lp_transaction_review.json`。

## 系统前提与匹配依赖

Ubuntu22.04 amd64、GCC11.4、CMake3.22.1、Python3.10；系统已安装lp-solve5.5.2.5-2build2。实际动态库`/usr/lib/lp_solve/liblpsolve55.so`606808B/SHAf7c840303366f87ea113c44a8aa1d3eaeca9eafbec72d716d9c84e25636c1576，依赖libcolamd/libc/libm，详细ldd及文件SHA在只读报告；不链接开发包附带静态库，不暗用HPIPM/HiGHS或系统替代路径。

本机缺lp_lib.h。仅下载并提取完全同版本Ubuntu universe官方开发包，不安装全局软件或依赖；apt索引固定文件467022B/SHA6dbbd05106558cab049632f92de961c57076cb484eac5f201b9d9dd2d8f2de18。实际已取得25个.h，运行库前后SHA不变，收据在`build/contact_persistent_lp_design_20261023/dependency/acquisition_before.json`及`acquisition_receipt.json`；首次下载位于仓库根，核SHA后移动到该dependency目录，不纳入git。复现从仓库根：

```sh
mkdir -p build/contact_persistent_lp_design_20261023/dependency
cd build/contact_persistent_lp_design_20261023/dependency
apt-get download liblpsolve55-dev=5.5.2.5-2build2
sha256sum liblpsolve55-dev_5.5.2.5-2build2_amd64.deb
dpkg-deb --extract liblpsolve55-dev_5.5.2.5-2build2_amd64.deb headers_prefix
```

不得覆盖已有依赖或证据；复现应使用新独占目录并核相同SHA。完整头闭包来自`headers_prefix/usr/include/lpsolve`，包含匹配lp_lib.h/lp_types.h等，不用自写ABI声明或访问lprec私有字段。依赖许可证/包元数据随dev包保留。实际头SHA由上述收据逐项列出，不称干净机或全外部输入闭包。

## 先行资格与固定落点

算法落点拟为`test/contact_persistent_dual_lp_offline`，只复用旧Problem及Interval头。资格先单独验证匹配头与既存动态库、REAL/MYBOOL/COUNTER ABI、version、所有公开getter默认profile；presolve关闭，其余默认记录冻结，不调参。禁止用set_maxpivot充当总迭代门，须核put_abortfunc/get_total_iter每solve计数和重置并保存abort前缀/终态。解析support正负坐标、phase非空/排空/UNKNOWN、box和物理列映射、重复改q、真实b目标变化、追加列和A改变重建都需纯合成测试。

正式core/driver的完整构建命令、target及具体测试列表须在接口资格完成且实现前协议冻结后，追加到独立执行补充；本文件与理论原字节随后冻结，不在看到实际候选后回写。CMake必须显式接收`LPSOLVE_INCLUDE_DIR`与`LPSOLVE_LIBRARY`，拒绝隐式其他版本；实际ELF/ldd/头/库/getter profile均留独立收据。新的模块构建及隔离按显式依赖执行；未链接/运行的scope不能预称通过。

实际执行前依次完成：独立理论读者→接口及合成资格→core/driver/独立reader单元及异常→开发和隔离构建→冻结源码/ELF/profile/输入及独立身份→一次原120门→一次原2182完整数学及450ms门。三对80%完整成本、同参考连续窗口、251完整源50ms及正式独立资格/控制接触均须前门通过才另冻执行，不从本说明继承PASS。全部命令均不注册预测源，不触发控制或仿真。

官方接口来源：[重复solve](https://lpsolve.sourceforge.net/5.5/solve.htm)、[沿最后basis重优化](https://lpsolve.sourceforge.net/5.5/set_basis.htm)、[总迭代getter](https://lpsolve.sourceforge.net/5.5/get_total_iter.htm)、[中止回调](https://lpsolve.sourceforge.net/5.5/put_abortfunc.htm)。来源只支持API合同，不支持任何实际加速/紧致性或50ms结论。
