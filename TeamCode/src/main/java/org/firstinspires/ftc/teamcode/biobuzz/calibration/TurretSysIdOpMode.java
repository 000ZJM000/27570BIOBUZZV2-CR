package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Open-loop system identification CSV logger for the 4xCR servo parallel turret.
 * Executes quasi-static ramps, multi-amplitude dynamic steps, and a frequency chirp within safe limits,
 * then exports CSV to /sdcard/FIRST/biobuzz/turret_sysid_latest.csv for offline Python optimization.
 */
@TeleOp(name = "08 云台 SysId 开环采集 CSV", group = "BIOBUZZ 自测")
public final class TurretSysIdOpMode extends CalibrationOp {
    private static final String LATEST_CSV = "turret_sysid_latest.csv";
    private static final double SAFETY_PAD = RobotConfig.TURRET_MARGIN + Math.toRadians(10.0);

    private String statusSummary = "未运行";
    private int loggedRows;

    @Override String intro() {
        return "自动运行开环斜坡 + 多幅值阶跃 + 正弦扫频并导出 CSV，供 Python 离线辨识与最优 PID/DLQR 生成。";
    }

    @Override void calibrate() throws InterruptedException {
        Turret turret = new Turret(hardwareMap, store, battery);
        try {
            if (!turret.calibrated()) {
                statusSummary = "缺少 01 云台舵机自动校准";
                telemetry.log().add(statusSummary);
                return;
            }
            if (turret.isAbsoluteCapable()) {
                turret.homeAtRight();
            } else {
                turret.teachingMode(true);
                if (!confirm("舵机已泄力。把云台轻摆到最右端，停稳后按 A 记零位。")) return;
                turret.homeAtRight();
            }
            if (!turret.encoderReady() || !opModeIsActive()) {
                statusSummary = "融合传感器未就绪";
                return;
            }
            turret.teachingMode(false);
            if (!confirm("清空云台周围！按 A 自动居中并开始 SysId 采集（约 25 秒），B 中止。")) return;

            double span = turret.span();
            double center = 0.5 * span;
            if (!TurretBench.go(this, turret, center, Math.toRadians(2.5))) {
                statusSummary = "云台自动居中失败";
                return;
            }

            List<String> rows = new ArrayList<>(2400);
            rows.add("timestamp_s,phase,cmd_u,fused_angle_rad,fused_vel_rad_s,raw_v0,raw_v1,raw_v2,raw_v3,active_sensors,battery_v");
            double t0 = Maths.time();

            // 1. Quasi-static positive & negative ramps (for kS and kV)
            runProfile("ramp_pos", 3.2, turret, span, t0, rows, t -> Math.min(0.55, 0.18 * t));
            recenter(turret, center);
            runProfile("ramp_neg", 3.2, turret, span, t0, rows, t -> -Math.min(0.55, 0.18 * t));
            recenter(turret, center);

            // 2. Dynamic multi-amplitude step pulses (for kA and pure delay L)
            double[] amps = {0.25, -0.25, 0.45, -0.45, 0.70, -0.70};
            for (double amp : amps) {
                if (!active()) break;
                String phase = amp > 0 ? "step_pos" : "step_neg";
                runProfile(phase, 0.60, turret, span, t0, rows, t -> t < 0.08 ? 0.0 : amp);
                runProfile("step_settle", 0.25, turret, span, t0, rows, t -> 0.0);
                recenter(turret, center);
            }

            // 3. Sine chirp 0.35 Hz -> 3.8 Hz (for bandwidth & delay)
            runProfile("chirp", 5.0, turret, span, t0, rows, t -> {
                double f = 0.35 + 0.69 * t;
                return 0.42 * Math.sin(2.0 * Math.PI * f * t);
            });
            turret.stop();

            if (rows.size() <= 20) {
                statusSummary = "采集样本过少，未保存 CSV";
                return;
            }
            loggedRows = rows.size() - 1;
            String timestamped = String.format(Locale.ROOT, "turret_sysid_%d.csv", System.currentTimeMillis() / 1000L);
            boolean okLatest = writeCsv(new File(store.directory(), LATEST_CSV), rows);
            boolean okArchive = writeCsv(new File(store.directory(), timestamped), rows);
            statusSummary = okLatest && okArchive
                    ? String.format(Locale.ROOT, "已导出 %d 帧至 %s/%s", loggedRows, store.directory().getAbsolutePath(), LATEST_CSV)
                    : "CSV 写入失败";
            telemetry.log().add(statusSummary);
        } finally {
            turret.teachingMode(false);
        }
    }

    @Override void showResults() {
        telemetry.addData("SysId 采集", statusSummary);
        telemetry.addData("样本行数", loggedRows);
    }

    private interface CmdProfile {
        double command(double elapsedSeconds);
    }

    private void runProfile(String phase, double duration, Turret turret, double span,
                            double t0, List<String> rows, CmdProfile profile) throws InterruptedException {
        if (!active()) return;
        try {
            runFor(duration, (t, dt) -> {
                turret.sample(dt);
                if (!turret.encoderReady() || !turret.motorResponding()) return false;
                double cmd = profile.command(t);
                if ((cmd > 0 && turret.angle >= span - SAFETY_PAD)
                        || (cmd < 0 && turret.angle <= SAFETY_PAD)) {
                    turret.power(0.0);
                    return false;
                }
                turret.power(cmd);
                double now = Maths.time() - t0;
                double[] v = turret.rawVoltages();
                rows.add(String.format(Locale.ROOT,
                        "%.5f,%s,%.5f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%d,%.3f",
                        now, phase, turret.output(), turret.angle, turret.speed,
                        v[0], v[1], v[2], v[3], turret.activeSensorCount(), battery.volts()));
                show("SysId · " + phase, "指令 %+.2f / 角度 %.1f° / 速度 %+.0f°/s / %d帧",
                        turret.output(), Math.toDegrees(turret.angle), Math.toDegrees(turret.speed), rows.size() - 1);
                return true;
            });
        } finally {
            turret.stop();
        }
    }

    private void recenter(Turret turret, double center) throws InterruptedException {
        if (!active()) return;
        if (Math.abs(turret.angle - center) < Math.toRadians(10.0)) return;
        TurretBench.go(this, turret, center, Math.toRadians(3.0));
    }

    private static boolean writeCsv(File target, List<String> rows) {
        File dir = target.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) return false;
        try (BufferedWriter writer = new BufferedWriter(
                new OutputStreamWriter(new FileOutputStream(target), StandardCharsets.UTF_8))) {
            for (String row : rows) {
                writer.write(row);
                writer.newLine();
            }
            return true;
        } catch (IOException failure) {
            RobotLog.ww("BioBuzzSysId", "CSV write failed (%s): %s", target.getAbsolutePath(), failure);
            return false;
        }
    }

    private boolean active() {
        return opModeIsActive() && !motionAborted();
    }
}
