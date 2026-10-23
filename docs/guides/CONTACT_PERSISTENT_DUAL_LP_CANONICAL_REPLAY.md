# 原模型证书读者修正与重放

本说明与CANONICAL_CERTIFICATE理论先于修正代码；只修改test-only Python读者，不修改共享源/控制器/原生资格程序或库。依赖仅Python3.10标准库fractions/math/struct/json/lzma/unittest，无新增安装。旧native14solve与v1FAIL保持，不重跑LP。

代码落点为`src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline`。`verify_api.py`从原冻结独立读者逐字节复制后作最小cost诊断修正，`test_verify_api.py`保留原15项并接入真实压缩夹具；夹具含原457072B JSONL、原profile/原API协议的精确文本及失败来源SHA，不含新的观测/GT。测试在独占临时目录展开文本核SHA，原资格程序和系统动态库均不执行。

仓库根运行：

```sh
cd src/aruco_precision_landing_cpp/test/contact_persistent_dual_lp_offline
python3 -B -m unittest -v test_verify_api
```

实际旧FAIL复现日志、修正后单元、读者执行前冻结及同raw重读收据均写入`build/contact_persistent_lp_design_20261023/canonical_reader`，独占不覆盖。CLI继续使用原raw、profile与原API协议三个精确输入，其CLI定义沿用原冻结读者；新输出额外注明CANONICAL合同SHA、cost回读差异和旧get_mat位身份门未通过。所有stdout/输入/测试前后SHA及旧读者/旧FAIL不变均记录。

本模块不链接原生库，等效隔离验证应将这两个Python文件及单一夹具复制到新目录、逐SHA核后运行相同命令，不能依赖原build目录或原始大电池。恢复只重跑Python和同raw读者；完整交付依赖边界见结果/证据索引。通过不授实际120/2182、源或控制资格。
