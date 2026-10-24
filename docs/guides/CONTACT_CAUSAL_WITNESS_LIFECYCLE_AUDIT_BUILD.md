# 原因果见证只读审计构建

先读CONTACT_CAUSAL_WITNESS_LIFECYCLE_AUDIT；仅Python3.10标准库json/lzma/fractions/struct/hashlib等，无新依赖、不加载LP/QR/NumPy/GT。新增test/contact_causal_witness_audit_offline/{inputs.py,audit.py,verify.py,test_audit.py}（inputs仅共享不可变输入/身份解析，两个数学判断器独立），源矩阵与全部原raw只读，RUN build/contact_causal_witness_audit_20261024使用新文件独占创建，不覆盖任何既有证据。

先写合成异常/边界/因果身份/原matrix SHA及source literal绑定测试，空复制源运行同一测试。实际前冻结脚本/理论/BUILD/原battery/capture/models/独立物理报告/原准备收据/相关源码/上一失败与成本收据SHA；实际只执行一份完整只读审计，再由独立整数内积读者对同原输入重算全部边及违反值，不能通过导入主判断器冒充独立。输入缺失按原恢复索引恢复并核SHA，不重跑source。

在仓库根，RUN须含before_execution.json且输出名不存在：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_causal_witness_audit_offline -v
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_causal_witness_audit_offline/audit.py --root . --run build/contact_causal_witness_audit_20261024
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_causal_witness_audit_offline/verify.py --root . --run build/contact_causal_witness_audit_20261024
```

预期原2182/1088/15340/194帧完整身份匹配，全部逐点/后继P覆盖与首违反行精确值、严格原点资格/时间记录独立一致。不是预注册通过率门，不因点被排除而判算法/物理失败；任何完整性/源版本/整数/Fraction矛盾立即停止。若全完成，保存小型真实收紧反例（完整source/target P、原点、版本、首违反行），并做只读回归。最终按AGENTS在规定ROS/传感器/OSQP环境对既有已隔离生产树重新build/test/test-result，独立新日志保留，不启动节点。同步唯一当前入口/NEXT、SYSTEM/HANDOFF及证据索引，精确本地提交不含CSV/build/install/log/大归档，不push/reset/clean/删除原证据。仅离线，H0/source/adoptable/fullgoal=false。
