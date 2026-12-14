# 4×CR 舵机云台系统辨识与数字孪生寻优工具

## 依赖安装
仅需标准科学计算库：
```bash
pip install numpy scipy pandas matplotlib
```

## 上车与离线闭环流程
1. **车端校准**：在 Driver Station 运行 `01 云台舵机自动校准 4舵机+4电位器`，生成 `/sdcard/FIRST/biobuzz/turret_servo_calib.json`。
2. **采集开环数据**：运行 `08 云台 SysId 开环采集 CSV`，导出 `/sdcard/FIRST/biobuzz/turret_sysid_latest.csv`。
3. **拉取到本地**：
   ```bash
   adb pull /sdcard/FIRST/biobuzz/turret_sysid_latest.csv .
   adb pull /sdcard/FIRST/biobuzz/turret_servo_calib.json .
   ```
4. **运行辨识与最优控制器生成**：
   ```bash
   python tools/turret_sysid/sysid_and_optimize.py \
       --csv turret_sysid_latest.csv \
       --calib-json turret_servo_calib.json \
       --out-dir sysid_out
   ```
   输出：
   - `sysid_out/turret_servo_calib.json`（可直接推回车端）
   - `sysid_out/sysid_fit.png`（开环辨识速度拟合与残差分布）
   - `sysid_out/step_comparison.png`（含 0.2s 非线性斜坡、齿隙、延迟、噪声的 5°/45°/180° 最优 PID+FF vs 延迟扩维 DLQR 对比）
5. **推回 Control Hub**：
   ```bash
   adb push sysid_out/turret_servo_calib.json /sdcard/FIRST/biobuzz/turret_servo_calib.json
   ```

## 本地闭环验证（合成数据）
```bash
python tools/turret_sysid/generate_synthetic_sysid.py --out tools/turret_sysid/sample_sysid.csv
python tools/turret_sysid/sysid_and_optimize.py --csv tools/turret_sysid/sample_sysid.csv --out-dir tools/turret_sysid/sample_out
```
