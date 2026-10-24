# 当前边际Taylor上限审计构建

先读CONTACT_MARGINAL_TAYLOR_CEILING_AUDIT。仅新增contact_current_witness_offline/audit_taylor_ceiling.py及对应纯算术测试；不修改生产/源/物理先验，不执行已STOP配置。复用contact_current_cohort_offline独立全P读者和persistent_forest的Fraction/80位NumPy1.21.5、mpmath1.3.0几何读者，Python3.10，无新依赖。

输入只读原02df…49921f全P、原7c5186ce…44b971流、原193参考和原axis2 CPJ（SHA cca01cfc…e63d92），不借GT/档案点作runtime。先运行新纯算术边界/负半径/错时钟测试，再运行一次只读审计；开发与空复制源各读同raw，报告须一致。所有日志/结果存build/contact_current_witness_20261024索引指向的外置永久retained_evidence/run_index，原零文件与失败都保留。

仓库根：
```bash
export PYTHONDONTWRITEBYTECODE=1
python3 src/aruco_precision_landing_cpp/test/contact_current_witness_offline/audit_taylor_ceiling.py --root "$PWD" --output build/contact_current_witness_20261024/marginal_ceiling_report.json
```

独立读者会重核z轴6组/564完整原证书，再做200闭cell floor/旧预算/可能段审计；不生成新预测盒或命令，H0/source/adoptable/fullgoal=false。原全部物理/求解/50ms门及完整离线目标保持。
