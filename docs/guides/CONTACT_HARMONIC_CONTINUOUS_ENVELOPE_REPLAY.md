# 连续包络恢复重放

当前机器已按索引完整恢复135预测成员；父依赖也分别有原档案、SHA和实际恢复凭证。保留冻结协议中的原依赖路径，不改原输入、旧源/球、失败或cal/test。

```bash
cd /path/to/ws_aruco_landing
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
RUN=build/contact_harmonic_continuous_envelope_20261018
RESTORED="$RUN/restored/repo"
mkdir "$RUN/new_independent_replay"
export TMPDIR="$PWD/$RUN/tmp"
python3 "$RESTORED/src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline/verify_continuous_envelope.py" \
  --run "$RESTORED/build/contact_harmonic_continuous_envelope_20261018" \
  --output "$RUN/new_independent_replay/report.json"
```

预期exit0，20例/4,000cell/4,020字段/8,020GT全部通过，H0、landing_success=null、runtime/window/execution均false。输出目录和文件必须新建，不覆盖原证据。所有运行时版本、命令环境、原始计时和退出记录在RUN；依赖沿用原NumPy/SciPy/mpmath，无新库。

`continuous_predictions.tar.xz`及`prediction_archive_manifest.json`保存预测/源码快照，`prediction_actual_restore.json`记录实际落盘核验。最终文档/独立报告/生命周期另封存，按当前证据索引恢复；只复制metadata不能代替完整父链。跨根目录迁移尚未验收，不能声称可任意重定位。

`cold_replay.py`已从恢复源码在空目录重建20个payload并全部逐字节同一，exit0、不读取profile/GT。原cold_replay目录不可覆盖；另行重放可在新的RUN副本执行同一脚本，保留其中的restored/repo及父依赖路径。核验版本Python3.10.12、NumPy1.21.5、SciPy1.8.0、mpmath1.3.0，完整`runtime_versions.json`及20份对照SHA在证据索引。
