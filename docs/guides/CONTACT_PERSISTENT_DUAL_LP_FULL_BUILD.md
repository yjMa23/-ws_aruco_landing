# 完整电池独立评价与读者构建

与FULL_VALIDATION一起先于代码。新落点仅在`test/contact_persistent_dual_lp_offline`添加`prepare_full_lowers.py`、`verify_full.py`及其测试；原native transaction/driver、ELF、原profile、verify_core/API及全部旧工具保持原字节，不重新构建或运行已过120。新代码不注册源、不链接控制器、不读取GT。

使用Python3.10标准库及既存独立纯数学helper：`contact_exact_support_offline/verify_battery.py`（原身份/3850/有限basis求交）、其verify_exact/verify_joint/verify_direction导入链；固定helper SHA在执行前清单逐项列出。评价部分单独依赖原环境已安装的SciPy/NumPy及既有`contact_primal_stream_offline/prepare_lower.py`的OPTIONS/raw_json/lower_vertex；只有prepare工具可导入scipy.optimize，完整读者不得导入SciPy、native库、producer或GT。不新安装/升级依赖，先记录Python路径/版本、实际模块及其文件/本地HiGHS库SHA；不把系统库外置称干净机。

先以合成case/mock独立LP测试固定736选择、原A/b/q/box/OPTIONS转交、每项一次/失败无重试、raw先写/fsync、严格有限顶点/全P与异常。完整读者测试phase非空/空/UNKNOWN、两个lazy映射生命周期、错版/顺序/EOF、原metadata/SHA/时钟、负/非有限/伪造证书、弱L/无L、假summary/450ms和实际失败后的失效重建；原23 GTest、11新reader/21旧API/2真实回归依需要保持，不为只新增独立Python改共享代码。

纯Python新模块从本目录运行`python3 -B -m unittest -v test_prepare_full_lowers test_verify_full`。等效隔离复制新/旧纯Python导入链及合成夹具到独占目录，逐SHA后运行同一命令，不执行实际candidate/评价LP。原native/头/系统库不改，沿CORE_BUILD显式依赖的既有隔离收据。

独占RUN为`build/contact_persistent_lp_full_20261023`。先冻结理论/本BUILD及方法/736输入选择来源，再完成开发和隔离单元；第一次评价前冻结完整方法/输入/SciPy模块和库。实际命令：

```sh
python3 -B src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline/prepare_full_lowers.py --inputs build/contact_primal_stream_20261023/inputs/battery.jsonl --legacy-report build/contact_exact_support_20261023/first_battery/independent_report.json --output-dir build/contact_persistent_lp_full_20261023/independent_lowers
```

该工具不读新raw，736tag只由旧报告产生且先持久记录，逐项结果及失败保留；有失败不追加求解。完成后把实际评价银行SHA及所有旧独立输入/历史身份纳入新candidate执行前清单，冻结原screen的同一ELF/全部源码/profile，才执行一次`transaction_probe --battery`。父实际计时必须覆盖输入open/spawn、全部原生输出flush/close/fsync/childexit，并保留初始化/超时/失败。

完整读者CLI为`verify_full.py --inputs <原battery> --raw <本次raw> --identity-report <原v2报告> --legacy-report <原完整数学报告> --additional-lowers <本次固定评价结果> --output <独占报告>`。它先核全部固定SHA/身份依赖，再streaming核2182/1088/15340和450ms，独占输出并复核全部输入前后不变；评价耗时、读者耗时与candidate outer分别报告。禁止在原生门失败后重跑native/改变银行翻案。新文档/日志在build中保持，精确本地提交只纳入模块、文档和小回归，不纳入完整电池/raw/库/大归档。
