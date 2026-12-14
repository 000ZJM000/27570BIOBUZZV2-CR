package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig.SensorCalib;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig.ServoCalib;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretSensorFusion;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretSensorFusion.FusionSample;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretServoDrive;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Three-stage automatic calibration OpMode for the 4xCR servo + 4-potentiometer parallel turret:
 * Stage 1: All-PWM-disabled right-stop zeroing & static ADC noise floor.
 * Stage 2: Manual CCW sweep for sensor polarity, voltage range, relative phase alignment, forward & span.
 * Stage 3: Per-servo isolated drive (other 3 PWM-disabled) for neutral trim, polarity, deadband, gain scale & backlash.
 */
@TeleOp(name = "01 云台舵机自动校准 4舵机+4电位器", group = "BIOBUZZ 自测")
public final class TurretAutoCalibOpMode extends CalibrationOp {
    private static final int COUNT = TurretServoConfig.COUNT;
    private static final double WRAP_JUMP_VOLTS = 0.85;
    private static final double SAFE_MARGIN_RAD = RobotConfig.TURRET_MARGIN + Math.toRadians(6.0);

    private String stage1Summary = "未运行";
    private String stage2Summary = "未运行";
    private String stage3Summary = "未运行";
    private final String[] servoSummaries = new String[COUNT];

    @Override String intro() {
        return "三阶段校准 4 颗 CR 舵机（ST1..ST4）及 4 路模拟电位器（ST1_A..ST4_A），保存 turret_servo_calib.json。";
    }

    @Override void calibrate() throws InterruptedException {
        TurretServoConfig cfg = TurretServoConfig.load(store);
        TurretSensorFusion sensors = new TurretSensorFusion(hardwareMap, cfg);
        TurretServoDrive drive = new TurretServoDrive(hardwareMap, cfg);
        Arrays.fill(servoSummaries, "未测");

        try {
            drive.disableAll();
            if (!sensors.hasHardware() || !drive.hasHardware()) {
                stage1Summary = String.format(Locale.ROOT, "硬件不足：舵机 %d/4，模拟口 %d/4",
                        drive.configuredCount(), sensors.configuredChannelCount());
                telemetry.log().add(stage1Summary);
                return;
            }

            // =================================================================
            // Stage 1: Full freewheel right-stop zeroing & ADC noise baseline
            // =================================================================
            if (!confirm("【阶段 1/3】全部舵机已泄力。将云台轻摆到最右端机械限位并保持静止，按 A 采样零位与底噪。",
                    () -> showRawVoltages(sensors))) {
                return;
            }
            double[][] vZeroSamples = new double[COUNT][120];
            int[] zeroCount = new int[COUNT];
            double[] tmpV = new double[COUNT];
            runFor(1.6, (t, dt) -> {
                sensors.readRawVoltages(tmpV);
                for (int i = 0; i < COUNT; i++) {
                    if (Double.isFinite(tmpV[i]) && zeroCount[i] < vZeroSamples[i].length) {
                        vZeroSamples[i][zeroCount[i]++] = tmpV[i];
                    }
                }
                show("阶段 1 · 静态采样底噪", "V = [%.2f, %.2f, %.2f, %.2f]",
                        tmpV[0], tmpV[1], tmpV[2], tmpV[3]);
                return zeroCount[0] < 100;
            });
            if (!active()) return;

            double[] vZeroMean = new double[COUNT];
            double[] vZeroStd = new double[COUNT];
            int healthyStatic = 0;
            for (int i = 0; i < COUNT; i++) {
                if (zeroCount[i] < 10) {
                    cfg.sensors[i].enabled = false;
                    vZeroMean[i] = Double.NaN;
                    continue;
                }
                double sum = 0;
                for (int k = 0; k < zeroCount[i]; k++) sum += vZeroSamples[i][k];
                double mean = sum / zeroCount[i];
                double sq = 0;
                for (int k = 0; k < zeroCount[i]; k++) {
                    double d = vZeroSamples[i][k] - mean;
                    sq += d * d;
                }
                double std = Math.sqrt(sq / zeroCount[i]);
                vZeroMean[i] = mean;
                vZeroStd[i] = std;
                cfg.sensors[i].enabled = true;
                double spanV = Math.max(0.5, cfg.sensors[i].vMax - cfg.sensors[i].vMin);
                cfg.sensors[i].noiseStdRad = Maths.clip((std / spanV) * cfg.sensors[i].activeSpanRad, 0.002, 0.15);
                healthyStatic++;
            }
            if (healthyStatic < 2) {
                stage1Summary = "有效模拟传感器不足 2 路";
                telemetry.log().add(stage1Summary);
                return;
            }
            stage1Summary = String.format(Locale.ROOT, "零位 %.2f/%.2f/%.2f/%.2f V, 底噪 %.1f/%.1f/%.1f/%.1f mV",
                    vZeroMean[0], vZeroMean[1], vZeroMean[2], vZeroMean[3],
                    vZeroStd[0] * 1000, vZeroStd[1] * 1000, vZeroStd[2] * 1000, vZeroStd[3] * 1000);

            // =================================================================
            // Stage 2: Manual sweep for polarity, voltage span, phase offsets & geometry
            // =================================================================
            List<double[]> sweep = new ArrayList<>(600);
            final int[] forwardIdx = {-1};
            if (!confirm("【阶段 2/3】请保持手握云台在最右端准备。按 A 开始后，缓慢顺滑逆时针（向左）转至正前方标记处。",
                    () -> showRawVoltages(sensors))) {
                return;
            }
            // Capture continuous sweep until user confirms forward mark, then left limit
            if (!recordSweepUntilA("逆时针转至【正前方】对齐标记后按 A", sensors, sweep)) return;
            forwardIdx[0] = Math.max(0, sweep.size() - 1);
            if (!recordSweepUntilA("继续逆时针转至【最左端】机械限位后按 A", sensors, sweep)) return;
            if (sweep.size() < 20) {
                stage2Summary = "手动扫掠采样过少";
                telemetry.log().add(stage2Summary);
                return;
            }

            if (!processSweep(cfg, sweep, forwardIdx[0], vZeroStd)) {
                stage2Summary = "传感扫掠解析失败，请匀速转动并检查接线";
                telemetry.log().add(stage2Summary);
                return;
            }
            sensors.setConfig(cfg);
            stage2Summary = String.format(Locale.ROOT, "跨度 %.1f° / 正前 %.1f° / 极性 [%+d,%+d,%+d,%+d]",
                    Math.toDegrees(cfg.spanRad), Math.toDegrees(cfg.forwardRad),
                    cfg.sensors[0].polarity, cfg.sensors[1].polarity,
                    cfg.sensors[2].polarity, cfg.sensors[3].polarity);

            // =================================================================
            // Stage 3: Per-servo isolated drive (neutral, polarity, deadband, scale, backlash)
            // =================================================================
            sensors.sample();
            sensors.homeWithPhase(cfg.rightStopPhaseRad);
            if (!cfg.hardwareCalibrated && Math.abs(cfg.sensorGearRatio - 1.0) >= 0.025) {
                // In Stage 2 the user just reached the left limit; compute current angle relative to sweep end
                double currentEndAngle = cfg.spanRad;
                double phase = sensors.unwrappedPhaseRad();
                sensors.homeWithPhase(phase - currentEndAngle * cfg.sensorGearRatio);
            }

            while (confirm("【阶段 3/3】舵机仍泄力。请把云台手动摆到约 50% 中间位置并松手，按 A 开始逐颗单舵机自测。",
                    () -> {
                        sensors.sample();
                        telemetry.addData("当前估算角度", "%.1f° / %.1f° (请摆至中央附近)",
                                Math.toDegrees(sensors.turretAngleRad()), Math.toDegrees(cfg.spanRad));
                    })) {
                sensors.sample();
                double ang = sensors.turretAngleRad();
                if (ang > cfg.spanRad * 0.25 && ang < cfg.spanRad * 0.75) break;
                telemetry.log().add("角度 %.1f° 离中央过远，请摆至中央附近。", Math.toDegrees(ang));
            }
            if (!active()) return;

            double[] measuredSpeeds = new double[COUNT];
            Arrays.fill(measuredSpeeds, Double.NaN);
            int calibratedServos = 0;

            for (int i = 0; i < COUNT && active(); i++) {
                if (!drive.isPwmSupported(i)) {
                    telemetry.log().add("警告：%s 不支持 PwmControl，无法硬件泄力", cfg.servos[i].name);
                }
                ServoCalib sc = cfg.servos[i];
                drive.enableSingle(i);
                sleep(60);

                // 3a. Neutral trim
                double neutral = findNeutral(i, drive, sensors);
                if (!active()) return;
                sc.neutralPos = neutral;

                // 3b. Bidirectional slow ramp -> polarity + pos/neg deadband
                double[] rawBreak = new double[2]; // [0]=posPWM (+dir), [1]=negPWM (-dir)
                int[] moveDir = new int[2];
                for (int k = 0; k < 2 && active(); k++) {
                    int pwmSign = k == 0 ? 1 : -1;
                    double[] res = rampBreakaway(i, pwmSign, neutral, drive, sensors, cfg.spanRad);
                    rawBreak[k] = res[0];
                    moveDir[k] = (int) Math.round(res[1]);
                    recenterSingle(i, cfg, drive, sensors);
                }
                if (!active()) return;

                if (moveDir[0] == 0 && moveDir[1] == 0) {
                    sc.enabled = false;
                    servoSummaries[i] = String.format(Locale.ROOT, "%s 未检测到起转，已禁用", sc.name);
                    continue;
                }
                sc.enabled = true;
                if (moveDir[0] != 0) sc.polarity = moveDir[0];
                else sc.polarity = -moveDir[1];

                double breakPlus = sc.polarity > 0 ? rawBreak[0] : rawBreak[1];
                double breakMinus = sc.polarity > 0 ? rawBreak[1] : rawBreak[0];
                sc.deadbandPos = Double.isFinite(breakPlus) ? Maths.clip(breakPlus, 0.005, 0.16) : 0.025;
                sc.deadbandNeg = Double.isFinite(breakMinus) ? Maths.clip(breakMinus, 0.005, 0.16) : 0.025;

                // 3c. Speed scale probe
                measuredSpeeds[i] = probeSpeed(i, sc, drive, sensors, cfg.spanRad);
                recenterSingle(i, cfg, drive, sensors);

                // 3d. Backlash measurement against passive 3 sensors
                double backlash = measureBacklash(i, sc, drive, sensors, cfg.spanRad);
                if (Double.isFinite(backlash)) sc.backlashRad = backlash;
                recenterSingle(i, cfg, drive, sensors);

                calibratedServos++;
                servoSummaries[i] = String.format(Locale.ROOT,
                        "%s pol=%+d mid=%.3f db=%.3f/%.3f spd=%.1f°/s bl=%.2f°",
                        sc.name, sc.polarity, sc.neutralPos, sc.deadbandPos, sc.deadbandNeg,
                        Double.isFinite(measuredSpeeds[i]) ? Math.toDegrees(measuredSpeeds[i]) : 0.0,
                        Math.toDegrees(sc.backlashRad));
                telemetry.log().add(servoSummaries[i]);
            }
            drive.disableAll();
            if (!active() || calibratedServos == 0) {
                stage3Summary = "单舵机校准中断或未检测到有效舵机";
                return;
            }

            // Normalize gainScale across active servos
            double[] validSpds = new double[COUNT];
            int spdCount = 0;
            for (int i = 0; i < COUNT; i++) {
                if (Double.isFinite(measuredSpeeds[i]) && measuredSpeeds[i] > 0.1) {
                    validSpds[spdCount++] = measuredSpeeds[i];
                }
            }
            if (spdCount >= 2) {
                double medianSpd = Maths.median(validSpds, spdCount);
                for (int i = 0; i < COUNT; i++) {
                    if (Double.isFinite(measuredSpeeds[i]) && measuredSpeeds[i] > 0.1) {
                        cfg.servos[i].gainScale = Maths.clip(medianSpd / measuredSpeeds[i], 0.75, 1.30);
                    }
                }
            }

            cfg.hardwareCalibrated = true;
            boolean saved = cfg.save(store);
            stage3Summary = saved
                    ? String.format(Locale.ROOT, "已保存 %d/4 颗舵机校准至 %s", calibratedServos, store.directory().getName())
                    : "保存 JSON 失败";
        } finally {
            drive.disableAll();
        }
    }

    @Override void showResults() {
        telemetry.addData("阶段 1（静态底噪）", stage1Summary);
        telemetry.addData("阶段 2（传感融合）", stage2Summary);
        telemetry.addData("阶段 3（舵机分配）", stage3Summary);
        for (int i = 0; i < COUNT; i++) {
            telemetry.addData("ST" + (i + 1), servoSummaries[i]);
        }
    }

    private boolean recordSweepUntilA(String prompt, TurretSensorFusion sensors, List<double[]> sweep)
            throws InterruptedException {
        tickLights();
        while (opModeIsActive() && gamepad1.a) {
            tickLights();
            sleep(20);
        }
        double[] tmp = new double[COUNT];
        while (opModeIsActive()) {
            if (gamepad1.b) {
                while (opModeIsActive() && gamepad1.b) {
                    tickLights();
                    sleep(20);
                }
                return false;
            }
            if (gamepad1.a) {
                while (opModeIsActive() && gamepad1.a) {
                    tickLights();
                    sleep(20);
                }
                return true;
            }
            sensors.readRawVoltages(tmp);
            sweep.add(tmp.clone());
            show("阶段 2 · 手动扫掠采集 (" + sweep.size() + " 帧)",
                    "%s | V=[%.2f, %.2f, %.2f, %.2f]", prompt, tmp[0], tmp[1], tmp[2], tmp[3]);
            tickLights();
            sleep(15);
        }
        return false;
    }

    private boolean processSweep(TurretServoConfig cfg, List<double[]> sweep, int forwardIdx, double[] vStd) {
        int n = sweep.size();
        double[] minV = new double[COUNT];
        double[] maxV = new double[COUNT];
        double[] netDelta = new double[COUNT];
        Arrays.fill(minV, Double.POSITIVE_INFINITY);
        Arrays.fill(maxV, Double.NEGATIVE_INFINITY);

        for (int t = 0; t < n; t++) {
            double[] row = sweep.get(t);
            for (int i = 0; i < COUNT; i++) {
                double v = row[i];
                if (!Double.isFinite(v) || v < 0.01 || v > RobotConfig.TURRET_ANALOG_MAX_VOLTAGE - 0.01) continue;
                minV[i] = Math.min(minV[i], v);
                maxV[i] = Math.max(maxV[i], v);
                if (t > 0) {
                    double vp = sweep.get(t - 1)[i];
                    if (Double.isFinite(vp)) {
                        double dv = v - vp;
                        double noiseFloor = Math.max(0.005, 3.0 * vStd[i]);
                        if (Math.abs(dv) < WRAP_JUMP_VOLTS && Math.abs(dv) > noiseFloor) {
                            netDelta[i] += dv;
                        }
                    }
                }
            }
        }

        int refIdx = -1;
        double bestSpan = -1.0;
        for (int i = 0; i < COUNT; i++) {
            SensorCalib s = cfg.sensors[i];
            if (!s.enabled || !Double.isFinite(minV[i]) || !Double.isFinite(maxV[i])) {
                s.enabled = false;
                continue;
            }
            double obsSpan = maxV[i] - minV[i];
            if (obsSpan >= 2.2) {
                s.vMin = minV[i];
                s.vMax = maxV[i];
            } else {
                s.vMin = Math.min(0.08, minV[i]);
                s.vMax = Math.max(3.22, maxV[i]);
            }
            s.polarity = netDelta[i] >= 0 ? 1 : -1;
            s.phaseOffsetRad = 0.0;
            if (obsSpan > bestSpan) {
                bestSpan = obsSpan;
                refIdx = i;
            }
        }
        if (refIdx < 0) return false;

        // Align relative phases using frames where both channel i and refIdx are safely away from deadzone edges
        for (int i = 0; i < COUNT; i++) {
            if (i == refIdx || !cfg.sensors[i].enabled) continue;
            double sumSin = 0.0, sumCos = 0.0;
            int matches = 0;
            for (double[] row : sweep) {
                double uRef = normU(row[refIdx], cfg.sensors[refIdx]);
                double uI = normU(row[i], cfg.sensors[i]);
                if (uRef > 0.12 && uRef < 0.88 && uI > 0.12 && uI < 0.88) {
                    double pRef = cfg.sensors[refIdx].polarity * uRef * cfg.sensors[refIdx].activeSpanRad;
                    double pI = cfg.sensors[i].polarity * uI * cfg.sensors[i].activeSpanRad;
                    double diff = Maths.wrap(pI - pRef);
                    sumSin += Math.sin(diff);
                    sumCos += Math.cos(diff);
                    matches++;
                }
            }
            if (matches >= 5) {
                cfg.sensors[i].phaseOffsetRad = Math.atan2(sumSin, sumCos);
            } else {
                // Fallback staggered 90-deg assumption if sweep didn't overlap cleanly
                RobotLog.ww("BioBuzzCalib", "Channel %d had few overlap samples (%d) with ref %d", i, matches, refIdx);
            }
        }

        // Unwrap entire sweep using calibrated circular fusion
        double startPhase = 0.0, forwardPhase = 0.0, endPhase = 0.0;
        double unwrapped = 0.0, lastFused = Double.NaN;
        boolean started = false;
        for (int t = 0; t < n; t++) {
            FusionSample sample = TurretSensorFusion.fuseVoltages(sweep.get(t), cfg, -1);
            if (!sample.valid) continue;
            if (!started) {
                lastFused = sample.fusedPhaseRad;
                unwrapped = sample.fusedPhaseRad;
                startPhase = unwrapped;
                started = true;
            } else {
                unwrapped += Maths.wrap(sample.fusedPhaseRad - lastFused);
                lastFused = sample.fusedPhaseRad;
            }
            if (t == forwardIdx) forwardPhase = unwrapped;
            endPhase = unwrapped;
        }
        if (!started) return false;

        double span = (endPhase - startPhase) / Math.max(0.1, cfg.sensorGearRatio);
        double forward = (forwardPhase - startPhase) / Math.max(0.1, cfg.sensorGearRatio);
        if (span < Math.PI / 2 || span > Maths.TURN + Math.toRadians(15)) {
            RobotLog.ww("BioBuzzCalib", "Invalid swept span %.1f deg", Math.toDegrees(span));
            return false;
        }
        cfg.spanRad = Math.min(span, Maths.TURN);
        cfg.forwardRad = Maths.clip(forward, 0.0, cfg.spanRad);
        cfg.rightStopPhaseRad = Maths.wrap(startPhase);
        return true;
    }

    private static double normU(double v, SensorCalib s) {
        if (!Double.isFinite(v)) return -1.0;
        return (v - s.vMin) / Math.max(1e-4, s.vMax - s.vMin);
    }

    private double findNeutral(int idx, TurretServoDrive drive, TurretSensorFusion sensors)
            throws InterruptedException {
        double mid = 0.50;
        for (int iter = 0; iter < 4 && active(); iter++) {
            drive.writeSingleRawPosition(idx, mid);
            sensors.sample();
            double startAng = sensors.turretAngleRad();
            final double[] endAng = {startAng};
            final double cmd = mid;
            runFor(0.28, (t, dt) -> {
                sensors.sample();
                endAng[0] = sensors.turretAngleRad();
                show("阶段 3 · ST" + (idx + 1) + " 找中位", "PWM=%.3f 漂移 %+.2f°",
                        cmd, Math.toDegrees(endAng[0] - startAng));
                return true;
            });
            double drift = endAng[0] - startAng;
            if (Math.abs(drift) < Math.toRadians(0.45)) break;
            mid = Maths.clip(mid - Math.copySign(0.012, drift), 0.45, 0.55);
        }
        drive.writeSingleRawPosition(idx, mid);
        return mid;
    }

    private double[] rampBreakaway(int idx, int pwmSign, double neutral, TurretServoDrive drive,
                                   TurretSensorFusion sensors, double spanRad) throws InterruptedException {
        sensors.sample();
        double origin = sensors.turretAngleRad();
        double[] found = {Double.NaN, 0.0};
        try {
            runFor(1.6, (t, dt) -> {
                sensors.sample();
                double ang = sensors.turretAngleRad();
                double delta = ang - origin;
                if (ang < SAFE_MARGIN_RAD || ang > spanRad - SAFE_MARGIN_RAD) return false;
                double offset = Math.min(0.26, 0.005 + 0.17 * t);
                drive.writeSingleRawPosition(idx, neutral + pwmSign * offset);
                show("阶段 3 · ST" + (idx + 1) + " 测起转", "偏移 %+.3f 位移 %+.2f°",
                        pwmSign * offset, Math.toDegrees(delta));
                if (Math.abs(delta) >= Math.toRadians(0.60)) {
                    found[0] = offset;
                    found[1] = Math.signum(delta);
                    return false;
                }
                return true;
            });
        } finally {
            drive.writeSingleRawPosition(idx, neutral);
        }
        return found;
    }

    private double probeSpeed(int idx, ServoCalib sc, TurretServoDrive drive,
                              TurretSensorFusion sensors, double spanRad) throws InterruptedException {
        double[] samples = new double[2];
        int count = 0;
        for (int dir : new int[]{1, -1}) {
            if (!active()) break;
            sensors.sample();
            double start = sensors.turretAngleRad();
            final double[] elapsed = {0};
            final double[] end = {start};
            double pos = Maths.clip(sc.neutralPos + dir * sc.polarity * 0.24, 0.05, 0.95);
            try {
                runFor(0.24, (t, dt) -> {
                    sensors.sample();
                    double ang = sensors.turretAngleRad();
                    end[0] = ang;
                    elapsed[0] = t;
                    drive.writeSingleRawPosition(idx, pos);
                    show("阶段 3 · ST" + (idx + 1) + " 测速", "角度 %.1f°", Math.toDegrees(ang));
                    return ang > SAFE_MARGIN_RAD && ang < spanRad - SAFE_MARGIN_RAD;
                });
            } finally {
                drive.writeSingleRawPosition(idx, sc.neutralPos);
            }
            if (elapsed[0] > 0.10) {
                samples[count++] = Math.abs(end[0] - start) / elapsed[0];
            }
        }
        return count > 0 ? Maths.median(samples, count) : Double.NaN;
    }

    private double measureBacklash(int idx, ServoCalib sc, TurretServoDrive drive,
                                   TurretSensorFusion sensors, double spanRad) throws InterruptedException {
        List<Double> diffsPos = new ArrayList<>();
        List<Double> diffsNeg = new ArrayList<>();
        int[] dirs = {1, -1, 1, -1};
        for (int dir : dirs) {
            if (!active()) break;
            double pos = Maths.clip(sc.neutralPos + dir * sc.polarity * 0.20, 0.05, 0.95);
            try {
                runFor(0.26, (t, dt) -> {
                    sensors.sample();
                    double ang = sensors.turretAngleRad();
                    if (ang < SAFE_MARGIN_RAD || ang > spanRad - SAFE_MARGIN_RAD) return false;
                    drive.writeSingleRawPosition(idx, pos);
                    if (t >= 0.08) {
                        FusionSample passive3 = sensors.sampleExcluding(idx);
                        double selfPhase = sensors.channelPhases()[idx];
                        if (passive3.valid && Double.isFinite(selfPhase)) {
                            double diff = Maths.wrap(selfPhase - passive3.fusedPhaseRad);
                            if (dir > 0) diffsPos.add(diff);
                            else diffsNeg.add(diff);
                        }
                    }
                    show("阶段 3 · ST" + (idx + 1) + " 测齿隙", "方向 %+d", dir);
                    return true;
                });
            } finally {
                drive.writeSingleRawPosition(idx, sc.neutralPos);
            }
        }
        if (diffsPos.size() < 3 || diffsNeg.size() < 3) return Double.NaN;
        double medPos = circularMedian(diffsPos);
        double medNeg = circularMedian(diffsNeg);
        double phaseBacklash = Math.abs(Maths.wrap(medPos - medNeg));
        return Maths.clip(phaseBacklash / Math.max(0.1, sensors.config().sensorGearRatio), 0.0, 0.20);
    }

    private static double circularMedian(List<Double> angles) {
        double ss = 0, sc = 0;
        for (double a : angles) {
            ss += Math.sin(a);
            sc += Math.cos(a);
        }
        return Math.atan2(ss, sc);
    }

    private void recenterSingle(int idx, TurretServoConfig cfg, TurretServoDrive drive,
                                TurretSensorFusion sensors) throws InterruptedException {
        sensors.sample();
        double center = 0.5 * cfg.spanRad;
        if (Math.abs(sensors.turretAngleRad() - center) < cfg.spanRad * 0.14) return;
        ServoCalib sc = cfg.servos[idx];
        try {
            runFor(1.2, (t, dt) -> {
                sensors.sample();
                double err = center - sensors.turretAngleRad();
                if (Math.abs(err) < Math.toRadians(6.0)) return false;
                int dir = err > 0 ? 1 : -1;
                double pos = Maths.clip(sc.neutralPos + dir * sc.polarity * 0.16, 0.10, 0.90);
                drive.writeSingleRawPosition(idx, pos);
                return true;
            });
        } finally {
            drive.writeSingleRawPosition(idx, sc.neutralPos);
        }
    }

    private void showRawVoltages(TurretSensorFusion sensors) {
        double[] v = new double[COUNT];
        sensors.readRawVoltages(v);
        telemetry.addData("4 路 Analog (V)", "%.2f / %.2f / %.2f / %.2f", v[0], v[1], v[2], v[3]);
    }

    private boolean active() {
        return opModeIsActive() && !motionAborted();
    }
}
