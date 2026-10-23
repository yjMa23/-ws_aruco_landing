# 原生半空间支持构建

编码前先冻理论/本说明与实际HPIPM/BLASFEO库/headers SHA。代码仅test/contact_native_support_offline；普通C++17，不requireROS/新依赖，不改父Interval或生产者。链接既有build/terminal_nmpc_readiness_20260918/deps/acados中的hpipm/blasfeo，include/hpipm/include及include/blasfeo/include，编译-O2 -std=c++17 -fno-fast-math -ffp-contract=off。库/头文件与许可证、编译版本/argv/env均保存，新的输出在build/contact_native_support_20261019。

实现最小row-major输入/HPIPM zero-H LP调用/Interval证书，普通GTest先异常及数学。冻结后消费原已交付40诊断的A/b与原未来q，不读GT/new模型/cal/test；全部280调用保留raw/status/证书/分段成本，Python Fraction独立重算。相关旧Interval/原半空间测试回归，恢复源码/固定运行依赖隔离编译重放并核非时间值/所有证书，最后保存literal原输入/源码/退出/log并实际恢复核SHA。新库/算法默认不接controller，不提前注册H。操作失败先原样保存并复现，不改变原数据/后端profile或用别的参数制造通过。
