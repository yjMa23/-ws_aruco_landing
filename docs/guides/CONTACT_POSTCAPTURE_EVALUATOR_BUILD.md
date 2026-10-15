# 接触后离线代理评价器构建与复现

2026-10-12，实现前登记。模块只在`test/contact_postcapture_offline`，不接ROS或生产controller；链接原DTO/math/独立TerminalContinuousPlant，不改变原文件。已有C++17/Eigen3/GTest和Python3/NumPy足够，无新依赖或安装。新参数来源和验收见[理论合同](../reference/CONTACT_POSTCAPTURE_EVALUATOR.md)。

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_postcapture_offline \
  -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DPython3_EXECUTABLE="$PYTHON"
cmake --build "$BUILD" --parallel 1
ctest --test-dir "$BUILD" --output-on-failure
"$PYTHON" src/aruco_precision_landing_cpp/test/contact_postcapture_offline/summarize_postcapture.py \
  --cases "$BUILD/cases" --independent "$BUILD/independent_postcapture.json" \
  --output "$BUILD/metrics_postcapture.json"
```

raw/build在/var/tmp新空目录；小证据在`build/contact_postcapture_evaluator_20261012`。C++生成fixture输入和h/h2/h4完整actual轨迹，独立Python只读输入/轨迹，不调用C++binary、被测force/dynamics或repo Python模型，独立实现解析甲板、四元数、四足力、RK4、事件与原39/42诊断；输出逐样本差、golden/convergence/物理恒等式及失败分类。

需包含已封存actual附加输入时，在配置命令增加`-DPOSTCAPTURE_ACTUAL_CASES="$FROZEN_COMMON_CASES"`，入口只接受原static场景的真实NORMAL_ZOH/TERMINAL末步，并交叉检查ADOPT、原accepted_request固定T、33物理和static source。manifest和generated fixture header由配置时读取输入生成，构建目录保存不可变fixture副本；错误来源导致配置失败。该附加case不参与新控制生成或旧成功率。

开发序列为冻结理论/fixture参数→普通CPP force/derivative/event→golden和异常→实际全轨迹→独立重放→h/h2/h4及原plant相关回归。使用单线程/单进程，主任务50ms有限性能运行时暂停重积分。共同actual末态输入是可选附加case，需要输入原steps/events/source的SHA与准确TERMINAL末时刻/实际u、old、cache采用身份；没有控制器续段则只能报告原cache延续的no-touch或代理接触，不能称旧任务成功。

每步log完整13状态/4cache/四足力与运动/39/42/功和冲量，记录first event split及前触exact对照。所有失败输入、trial、日志和退出码保留。源码/依赖/index/旧模型与关键旧输入SHA保护；输出完整量化门。隔离重复构建不是新独立实验样本。公共README/SYSTEM/NEXT由主任务同步；禁令和GOAL未验收状态保持。
