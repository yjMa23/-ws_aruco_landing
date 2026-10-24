# 真实发现停止后的只读复核

原配置已按CONTACT_ROW_CONE_LIVE_DISCOVERY/BUILD停止，不再执行run_live、原670/5500、源或正式caltest。下面只读实际raw且无LP/QR/native新调用，输出名须不存在：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 src/aruco_precision_landing_cpp/test/contact_row_cone_offline/audit_live_failure.py --fixture src/aruco_precision_landing_cpp/test/contact_row_cone_offline/fixtures/live_negative_discovery.json.xz --original build/contact_row_cone_support_20261024/incremental_actual/input.json --input build/contact_row_cone_live_discovery_20261024/actual/input.json --raw build/contact_row_cone_live_discovery_20261024/actual/stdout.cbor --output build/contact_row_cone_live_discovery_20261024/audit_new.json
```

合成/小夹具回归可运行（新-B不能覆盖冻结构建）：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_row_cone_offline -B build/row_cone_live_synthetic_new -DCMAKE_BUILD_TYPE=Release -DCONTACT_ROW_CONE_LIVE=ON -DLPSOLVE_INCLUDE_DIR="$PWD/build/contact_persistent_lp_design_20261023/dependency/headers_prefix/usr/include/lpsolve" -DLPSOLVE_LIBRARY=/usr/lib/lp_solve/liblpsolve55.so
cmake --build build/row_cone_live_synthetic_new -j2
ctest --test-dir build/row_cone_live_synthetic_new --output-on-failure
ROW_CONE_PROBE="$PWD/build/row_cone_live_synthetic_new/row_cone_probe" PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_row_cone_offline -p 'test_*.py' -v
ROW_CONE_LIVE_PROBE="$PWD/build/row_cone_live_synthetic_new/row_cone_live_probe" PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_row_cone_offline -p 'live_*test.py' -v
```

预期28 GTest、原20 Python、live18 Python，含原负乘子/旧正证书小夹具；这些synthetic不调用真实670。等效隔离构建与匹配头提取/动态库SHA要求见原BUILD、RUN/isolated/source_provenance.json及全部构建日志。最终readonly reader树与已编译native源逐字节一致收据在isolated_final。原语和默认OFF目标不需lp-solve，只有显式ON依赖匹配原动态库。

AGENTS全仓重验精确命令/环境在RUN/package_incremental_commands.json和package_incremental_environment.json，使用上一RowCone里程碑已经离线验证14固定VRX blob的隔离生产build/install树，三包build/test/test-result全0、791项通过；源CMake只增加未被生产引用的standalone opt-in目标，没有节点启动。不把同raw报告/已见回归叫未见controller或源50ms/实际命令plant接触驻留成功。
