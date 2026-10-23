# 六通道连续联合包络重放

在仓库根目录；依赖及固定版本见CONTACT_JOINT_CONTINUOUS_ENVELOPE_BUILD.md。已有RUN以open-x保护，不覆盖/重启。先校验build/contact_joint_continuous_20261019/original_manifest.json和original_actual_restore.json的archive SHA；安全解包original_reference.tar.xz到新空目录，所有成员均普通文件且必须逐项对manifest核SHA。真实冷重放已保存在restored/repo，退出码均0，参见restored_proofs.json。

以下以新ROOT为原archive解出的repo、新RUN为ROOT/build/replay；不要把新RUN设为原始存档。复制原inputs/、evaluation_inputs/及verified_input_receipt.json至新RUN，mkdir新RUN/tmp。设置PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、PYTHONPATH=''、TMPDIR=新RUN/tmp；在ROOT内顺序执行：

```bash
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_joint_continuous_offline -p 'test_*.py'
python3 src/aruco_precision_landing_cpp/test/contact_joint_continuous_offline/run_development.py --run "$RUN"
```

按run_development的原始命令和original_output_freeze.json字段创建新输出SHA冻结（所有cases和inputs/development_index/verified_input_receipt）；独立读者不接受未冻结数据。然后：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_joint_continuous_offline/verify_continuous.py --run "$RUN" --output "$RUN/independent_report.json"
python3 src/aruco_precision_landing_cpp/test/contact_joint_continuous_offline/evaluate_development.py --run "$RUN"
```

完整可执行复制/冻结/顺序命令见原RUN/archive_replay.py及各*.command.json；原20约13s、全数学约29s、GT约10s，不含前置父完整源。期望10单元、20payload、4000cell/4020node、8020 GT、全退出0，payload与原字节同一。验证GT必须在完整数学PASS后。父大源完整重建另按CONTACT_LOCAL_COEFFICIENT_REPLAY.md，不以本模块快照重放替代父证明。

verified_lifecycle.tar.xz按verified_lifecycle_manifest.json核SHA后叠加原base，冷逻辑目录为repo/build/contact_joint_continuous_cold_20261019。completion_receipts.tar.xz含最终索引/文档/恢复收据再叠加，验证每个manifest；实际恢复收据给出写出/fsync/重读字节数，不是tar列表检查。
