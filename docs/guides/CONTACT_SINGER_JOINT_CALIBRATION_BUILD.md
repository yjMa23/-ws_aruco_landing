# Singer联合校准/独立测试离线构建

项目根运行，RUN=build/contact_singer_joint_calibration_20261016。使用同父C++17/Eigen3/GTest及已有Python3/numpy/scipy/lzma/tarfile，无新库。环境TMPDIR=/run/user/1000、PYTHONDONTWRITEBYTECODE=1、OMP/OPENBLAS=1；实际工具版本/继承-D全部记录。

1. verify_parent.py核HEAD80afcbc、父45543bab0a17e98c30d1c002b1c0d4073b5014de5eba80512d588250c6553d5a、171档案/补充aa56da0085ab621422ca78c04b3e2b2daa2fb59d63fc619240fa44cd6fea54e7、1458源码与sole staged；冻结理论/构建/protocol/原profile SHA后实现。
2. configure.py build/reproduce继承原coarse配置-D与frozen manifest，CMake -S test/contact_singer_calibration_offline -B RUN/build(reproduce)，--target sensor_generator grid_export singer_source_test streamed_observation_test streamed_estimator_regression -j1。source_export旧文件只复制到新grid_export，移除201文件输出，原kernel/21点/支持不改；同原五源实际核coarse.bin/frame_meta逐字节同父，最终测试/实际binary都留SHA。
3. python3 RUN/run.py codec_tests python3 test/contact_singer_calibration_offline/test_literal_codec.py；对旧development bytes/rng/畸形tar等实际write/fsync/roundtrip；严格按理论codec封存.sjc，无lossy或浮点重建。
4. calibration_runner.py --role calibration：每scene1..99，sensor_generator --profiles RUN/canonical_profiles.csv --role calibration --scene INDEX --replica N --output NEW_SENSOR_DIR，grid_export --input NEW_SENSOR_DIR/observations.csv --output NEW_PRED_DIR。每case完整读/独立核观测MT/模型/误差/score，archive→实际完整restore→独立重放，保存全部command/exit/log/配置和完整I/O，成功后才回收自身副本；不可跳seed重试救援。进度按case-index.jsonl/state写盘。
5. freeze_calibration.py只读495个恢复核过的score，按原rank99冻结artifact→literal封存→实际恢复→独立rank/bound验证。guard验证artifact与当前源码/protocol/所有cal成员SHA及495数量；只有该成功凭证存在才允许runner --role test。test每scene1..100，按同样完整证据路径生成/评价/封存/实际恢复，artifact SHA前后不变。独立最终统计和门退出0/1保存；FAIL不覆盖，不回调参数。
6. 两build同一每case观测重放比全部预测/元数据（timing单独），原source8/Singer7/两套stream4+estimator11/Python数学/父隔离三包791；同一包prefix复用需明确，不能当新空目录包或未见controller。
7. 同步六公共文档及VALIDATION/EVIDENCE_INDEX，seal source/compiled deps/binaries/全部logs/exits/protocol/newcal artifact/test/failures及逐caseliteral archives；独立核全部SHA与实际恢复receipt。自身最终seal/review输出单独supplement避免自SHA循环，跨/home和/var/tmp的持久路径全部列明。

本模块grid事件/数据源只有显式仿真统计资格，producer仍H0，无控制/plant/像素生成。frame耗时覆盖CSV读取/原估计/冻结预测（含内部201计算）/21grid同步记录，进程总耗时/生成器/codec/evaluator另记，不是完整上游或WCET。新test不是未见controller，保留controller namespace100seed且本模块禁止生成。
