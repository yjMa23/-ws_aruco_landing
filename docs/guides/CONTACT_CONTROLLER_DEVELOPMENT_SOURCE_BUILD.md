# 控制器开发观测源的构建与复现

2026-10-13，编码前登记。[理论](../reference/CONTACT_CONTROLLER_DEVELOPMENT_SOURCE.md)定义固定I/O、域和验收。复用C++17/GCC11.4/Eigen/GTest/CMake3.22/Python3.10/NumPy原依赖，不新增库。修改只限sensor-only generator新增显式development入口及独立检验，旧generate/generate-prospective/replay三个行为不变。

先将完整旧generator保存及记录SHA，写新入口缺失的实际FAIL；新空Release/compile_commands构建synthetic_prediction_dataset，实际generate-controller-development只生成预注册五seed。新路径用replay-inertial-config 2，配置值仍来自原development冻结，不访问新test/不重新选择参数。源角色/数量和旧config不同，原配置身份仅作声明域参照，不能改原artifact byte/hash。

独立Python需实现标准mt19937（或按经过独立标准向量检验的NumPy RandomState原uint32流）逐draw复算，不能调用被测generator生成参考。校验dropout/六noise/原pose数值误差≤1e−12、独立刚体运动≤1e−10，以及原估计器参数/21网格/0..1s/无效来源字段、角色/seed disjoint。实际新source生成/replay和独立参考必须保存命令、退出、日志及SHA；core/原算法未变时复用原独立Estimator11及统计数学资格，对source新增非平凡分支实际回归。精确执行命令与结果完成后补入本指南/结果报告/SYSTEM，NEXT只留尚未验收工作。

## 实际命令

```text
cmake -S src/aruco_precision_landing_cpp/test/synthetic_prediction_offline -B <new-build>
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build <new-build> --target synthetic_prediction_dataset deck_motion_estimator_test -j2
<new-build>/synthetic_prediction_dataset generate-controller-development <new-source>
<new-build>/synthetic_prediction_dataset replay-inertial-config <new-source>/observations.csv <new-source>/predictions.csv 2
python3 src/aruco_precision_landing_cpp/test/synthetic_prediction_offline/test_controller_development_source.py
  --source <new-source> --original-joint <read-only-old995>
  --legacy <new-legacy-generated> --original-legacy <read-only-old120> --output <new-report>
ctest --test-dir <new-build> -R '^deck_motion_estimator_test$' --output-on-failure
```

旧原source位置及全部实际完整命令见RUN process/result/log；独立脚本生成origin_gate.csv前要求不存在，不能覆写。源角色development且新config SHA不等旧995 config；不能改原artifact.source_config_sha以凑匹配。当前controller/guard未消费，新正式test待完整controller协议冻结后生成。
