# 精确非负支持证书构建

先读docs/theory/CONTACT_EXACT_SUPPORT_CERTIFICATE.md；此文及理论/独立审查完成前不编码。旧contact_primal_stream_offline的117/120结果保持STOP；新目录只实现统一的发现基→精确非负权重→binary64向外证书，不改旧冻结入口或替换其raw。

依赖沿用原C++17、Eigen3.4、json3.10.5、GTest1.11、OpenSSL3、固定HPIPM/BLASFEO私有prefix；显式增加本机已有Boost1.74 header依赖(cmake find_package(Boost 1.74 REQUIRED)，Boost::headers)，不安装/升级。Release/-O2/-fno-fast-math/-ffp-contract=off；solver100/1e−9、原source50ms和全部物理门不变。

模块最小落点：exact_support.hpp/.cpp（dyadic解码、整数Bareiss、exact符号/等式核、整数商下舍组装新w/Interval U，拥有自身结果），独立GTest；固定驱动仅持有不可变fullP和原Session、实际carry行ID/NUMERIC_OPTIMUM/fullnumeric门与唯一后端预算。复用原phase实现；不为一次性需要建立通用策略、精度阶梯或另一个LP。

数据：已冻结原screen/battery完整A/b/q→原数值发现→统一exact构造→新schema/raw+exact+w+U→独立Fraction读者/L与固定门。producer不得读独立L/旧λ/旧报告；exact输入只来自当前实际fullP/q/基ID。显式记录原数值微负、exact负/零/正、所有拒绝/回退及耗时；新w与原raw不同是证书重新构造，不更新原raw。

按理论先单元/故障、独立读者负例及冻结，再一次120；过门才完整2182身份资格/1088phase/15340支持，再三对80%/450ms，再同参考200cell，再实际完整源。任何阶段FAIL停止，不参数重试。旧18KB真实失败夹具可作已见regression，不能作为新120成功的替代。

编译使用独立NATIVE目录和明确PINNED_PREFIX；运行显式其lib。所有源码/headers/vendor/实际ELF/输入/读者/工具SHA在执行前绑定，依赖版本登记；源码复制到独立目录实际重建测试。所有raw/失败/前缀/命令/退出留在build/contact_exact_support_20261023新独占目录，不写旧RUN或覆盖旧证据。必要proof构造/编码/flush/close/fsync均属成本；静态小屏不称完整source/控制/plant资格。实际构建命令在实现时补齐对应target，不先称构建通过。

首个驱动保持原fixed case输入、joint_result/joint_case_timing/joint_summary及H0/不可采用字段，但result/summary显式proof_schema=contact_exact_basis_v1。每个support保留全部v1 raw字段，并添加exact对象：attempted/valid/reason/rows/lambda_exact（有理数字符串）/weights/positive_underflow/bound(null或finite)/total_s。原raw_lambda不改；选中新证书时accepted_source=EXACT_BASIS_CONSTRUCTION，selected rows/weights绑定exact，primal绑定实际fresh numeric点。zero及未到合格入口时exact.attempted=false；构造失败的exact负向量/原因仍保留，完整后端路径保持DISCOVERY_BACKEND/GUARD_BACKEND且最多一次。新读者不得放宽或修改旧verify_joint.py规则，独立重核新来源并复用原身份/矩阵/数值/下界纯函数。第一筛选沿用已冻结same120 fullP/q及同一408e55fc…74456独立下界，禁止新producer读下界文件。

实际最小构建命令（实现target已落地，依赖由前述声明提供）：

```sh
cmake -S SOURCE/contact_exact_support_offline -B NATIVE \
  -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX=PINNED_PREFIX
cmake --build NATIVE -j2
LD_LIBRARY_PATH=PINNED_PREFIX/lib ctest --test-dir NATIVE --output-on-failure
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest discover \
  -s SOURCE/contact_exact_support_offline -p test_verify_exact.py -v
```

新target为exact_certificate/exact_stream/exact_probe及11组exact_support_test、15组exact_stream_test；父8套测试作为旧源回归一并构建。数字只描述已写测试范围，实际退出与构建/输入/ELF freeze以RUN收据为准。原37项玩具CLI用旧test_probe_contract.py专用入口验证新exact_probe，同样不组成实际120。独立verify_exact.py必须输出新路径，固定原screen与408e55fc…下界；math通过前不能运行完整candidate电池或成本配对。

完整历史身份与数学独立读者已实际执行，候选按原门STOP，详见结果/索引。以下是审查工具接口，不是重跑已停候选的许可；完整数据均已见development。`verify_battery_rows.py`依赖系统Python3.10/NumPy1.21.5与原独立outward helper，完整捕获/194frames/275models/原电池必须由结果索引的exact SHA提供。它不执行QR/LP/native；全部A/b/q/pad及历史版本逐binary64核对。`verify_battery.py`只消费已冻结身份报告、完整raw、固定3850旧端点及实现前有限L合同；逐Fraction核全部支持、phase与紧致性。无合格L即失败，不取producer数值点。输出必须使用不存在的新文件，exclusive/fsync；CLI字段及完整实际命令在RUN对应command收据中。

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest discover \
  -s SOURCE/contact_exact_support_offline -p 'test_verify_battery*.py' -v
python3 -B SOURCE/contact_exact_support_offline/verify_battery_rows.py --help
python3 -B SOURCE/contact_exact_support_offline/verify_battery.py --help
```

两个新读者各16组合成，覆盖缺失/乱序/非有限/版本和物理行篡改、固定2182组/1088phase/15340方向、LS979拒绝/980接纳、控制臂不冒称LS及输出独占。完整真实数学报告退出1是保留的FAIL，不能用合成PASS代替；不继续成本配对、源或资格。新增读者不修改C++/旧安全门，包级791结果不替代独立工具测试。完整证据封存与实际恢复仅回放单元测试，不再次运行已停candidate或大规模数学读者。

新增64KB完整真实偏松夹具的6项回归可独立执行：

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest discover \
  -s SOURCE/contact_exact_support_offline -p test_full_battery_failure_fixture.py -v
```

此测试重新核已有原件证书与固定精确点，复现失败，不执行原candidate/新LP/寻点；结果为6项测试通过且两项实际候选tightness仍FAIL。
