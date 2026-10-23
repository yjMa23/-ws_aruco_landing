# 单调RHS对偶基复用：构建顺序

实验已因原3005时限FAIL拒绝，当前主源码已恢复，不含新开关。复现该负结果须使用build/contact_monotone_dual_20261019/frozen_source/repo，并叠加experiment_closed_source/repo的实际关闭文件；只在新的构建/输出目录重放，保留全部输入/原始ELF/退出码。不能对当前后验乘积源码直接使用实验CLI，不能复用未通过的源身份。原87 C++和243查询独立顶点结果只覆盖该快照；完整新模式模型数学/GT未运行，保持未资格状态。

先核对CONTACT_MONOTONE_DUAL_CACHE理论和当前完整后验乘积源的原始ELF/源码/输入快照。当前原3005数学worker继续原身份，不重启，不修改其冻结读者。

1. 保留原Support默认行为；新选项仅在原对偶有效门内复用原Interval认证，不需要原始点可行。无有效基/对偶则原回退。补顶点被切除、对偶离锥、异常/追加/单调RHS及精确顶点外包含测试。
2. Axis与开发exporter显式选择新模式，原默认和RHS-only不改变。先实际C++/独立数学与默认回归，再冻结当前源/输入/ELF，仅原3005和所需development因果前缀；完整数学后GT，保留全部FAIL与原budget。
3. 实际独立构建/冷重放/数据恢复，记录初始化及非初始化mean/P95/P99/max、50ms miss和范围。原始基不可行仅表示不用它充当可行witness；所有控制/plant状态必须来自实际连续执行。源门、初始化、真实可达窗口、独立新cal/test与未见controller、全上游时限及公平接触实验仍按原合同分别验收。

仍用固定CMake/C++17/GTest/Eigen及原HPIPM/BLASFEO/nlohmann_json，无新增依赖，不stage/commit/push。
