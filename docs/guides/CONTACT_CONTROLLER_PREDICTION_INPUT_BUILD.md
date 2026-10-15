# 控制开发源连续预测输入的构建

2026-10-13，编码前登记。[合同](../reference/CONTACT_CONTROLLER_PREDICTION_INPUT.md)。C++17/GCC11.4/Eigen/GTest/CMake与原Python/NumPy/原acados/FULL复用，不加依赖。

先新空Release构建原observed_prediction_export，不改其数学；新wrapper严格认证development source独立验证SHA及旧calibration/qualification/domain。输出selected/bounds/observations/gate/metadata，调用原C++export，并使用独立公式脚本核全201点/传播/原21 anchor/20 endpoint/旧必要空集。独立脚本新增显式predictor-binary路径供新源因果检验，默认旧路径不变。原wrapper/原source不重写。

验证后另生成不可变新proof，记录code/domain/原statistical SHA与新source/export/independent SHA、realH0/runtime/execution=false；随后最小注册精确proof，来源decoder仅为两个已登记固定五身份选择，不扩任意输入。每次新空build/输出保存完整argv/env/exit/log、source/library与依赖SHA。先实际旧域拒绝，再登记并实际新消费/独立重放/相关回归/安全包。完整命令和结果本轮完成后补齐，不以编译代替交付。

## 实际复现入口

原桥新空Release/compile_commands构建。export_controller_development_prediction.py --source <new-development> --verified-development <sealed-independent-source.json> --original-joint <old-readonly-995> --binary <new-build>/observed_prediction_export --output <new-empty-export>逐完整SHA/域认证后调用原数学。test_observed_prediction_independent.py --export <new-export> --source <development> --binary <bridge> --predictor-binary <original-config2-predictor> --output <new-report>独立重算全dense并测试因果/unknown/NaN。

新proof固定SHA c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5，完整derived_development_proof.json在RUN。消费test/contact_controller_prediction_offline用原完整PACKAGE_ROOT/PX4_SOURCE/OSQP-prefix/reservation/acados/FULL pins及新runtime；精确argv见RUN/configure_consumer.py/consumer_configure.log。run_controller_prediction.py --export <new-export> --source <development> --proof <new-proof> --binary <new-runtime>/controller_prediction_test --output <new-empty-cases>先auth所有source/export/proof再实际运行。独立test_controller_prediction_independent.py --export <new-export> --actual <cases> --output <new-report>，无tested binary调用。finite边界新filter单独跑，不覆写现有输出。

原15 hierarchy/old Source4/delay2分别在新空build/输出执行，完整argv/env/exit/log在RUN。安全包按原setup+pins新空colcon symlink-install/Release/compile_commands，先逐名审计与实际选择33 pure C++，再colcon test/results；原core/proof/input/编译依赖及运行库SHA均保存。新60.474485ms FAIL不替换旧deadline、无compute/adoption lag或实机资格。
