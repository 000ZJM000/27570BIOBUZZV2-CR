package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PinpointPose;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Drive;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.Turret;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.Plant;

@TeleOp(name = "02 云台全套 辨识·联动·PID", group = "BIOBUZZ 自测")
public final class TurretCalibration extends CalibrationOp {
    private double homePhaseRad;
    private String geometry = "未测", plant = "未测", friction = "未测", coupling = "未测", pid = "未测";
    private TurretPidCalibration.Tuning tuning;

    @Override String intro() {
        return "基于 01 舵机校准，一次完成云台动力学辨识、摩擦表、底盘联动、PID 及回转验收。";
    }

    @Override void calibrate() throws InterruptedException {
        Turret turret = new Turret(hardwareMap, store, battery);
        try {
            if (!turret.calibrated()) {
                geometry = "缺少 01 校准";
                telemetry.log().add("请先运行「01 云台舵机自动校准 4舵机+4电位器」完成 ST1..ST4 及模拟传感器校准。");
                return;
            }
            geometry = String.format("已加载 01（跨度 %.1f°，正前 %.1f°）",
                    Math.toDegrees(turret.span()), Math.toDegrees(turret.servoConfig().forwardRad));
            if (turret.isAbsoluteCapable()) {
                turret.homeAtRight();
                homePhaseRad = turret.homePhaseRad();
            } else {
                turret.teachingMode(true);
                if (!confirm("4 颗舵机已泄力。把云台轻轻摆到最右端，停稳后按 A 记零位。")) return;
                turret.homeAtRight();
                homePhaseRad = turret.homePhaseRad();
            }
            if (!turret.encoderReady() || !opModeIsActive()) {
                telemetry.log().add("模拟融合传感器未就绪，请检查 ST1_A..ST4_A。");
                return;
            }

            if (!turret.plantIdentified() || confirm("A 重测 4 舵机开环动力学与刹车模型，B 沿用已有动力学。")) {
                if (!center(turret)) return;
                while (!TurretIdentify.runQuickIdentification(this, turret)) {
                    plant = "未通过，保留上次值";
                    if (!opModeIsActive() || motionAborted()
                            || !confirm("开环动力学未通过。A 回中后重试，B 结束。") || !center(turret)) return;
                }
                plant = "已保存";
            } else {
                plant = "沿用已保存";
            }
            if (!turret.hasFrictionMap() || confirm("A 重测多区段静/动摩擦表，B 沿用已有摩擦表。")) {
                TurretIdentify.FrictionRun measurement = new TurretIdentify.FrictionRun(this);
                friction = measurement.run(turret);
                if (!opModeIsActive() || motionAborted() || measurement.feedbackLost()) return;
            } else {
                friction = "沿用已保存";
            }

            turret = new Turret(hardwareMap, store, battery);
            turret.homeAtRight(homePhaseRad);
            turret.teachingMode(false);
            if (!turret.encoderReady() || !turret.motorResponding()) return;
            if (!confirm("轮子落地、清空周围并保持底盘静止。A 进入联动与 PID 流程，B 结束并保留当前参数。")) return;
            boolean runCoupling = confirm("A 运行底盘双向联动补偿，B 跳过联动直接进 PID 选项。");
            boolean runPid = confirm("A 运行云台 PID 搜索与双向回转验收，B 跳过 PID。");
            if (!runCoupling && !runPid) {
                coupling = "沿用已保存";
                pid = "沿用已保存";
                return;
            }
            PinpointPose pose = new PinpointPose(hardwareMap, battery);
            if (!initializePinpoint(pose)) {
                coupling = "Pinpoint 航向未就绪";
                return;
            }
            Drive drive = new Drive(hardwareMap);
            try {
                if (runCoupling) {
                    double[] startingGains = turret.pidGains();
                    Plant model = Plant.load(store);
                    turret.setPidGains(model.pidSeed(model.baseline()));
                    coupling = YawCalibration.runCoupling(this, drive, pose, turret)
                            ? "双向验收并保存" : "未通过，沿用上次值";
                    if (!opModeIsActive() || motionAborted() || !turret.motorResponding()) return;
                    turret.setPidGains(startingGains);
                } else {
                    coupling = "沿用已保存";
                }
                if (runPid) {
                    tuning = new TurretPidCalibration.Tuning(this);
                    pid = tuning.tune(turret, drive, pose) ? "已验收并保存" : "未验收，沿用上次值";
                } else {
                    pid = "沿用已保存";
                }
            } finally {
                drive.stop();
            }
            if (opModeIsActive() && !motionAborted()) verifySensorReturn(turret);
        } finally {
            turret.teachingMode(false);
        }
    }

    @Override void showResults() {
        telemetry.addData("硬件 / 动力学 / 摩擦", "%s / %s / %s", geometry, plant, friction);
        telemetry.addData("联动 / PID", "%s / %s", coupling, pid);
        if (tuning != null) tuning.showResults();
    }

    private void verifySensorReturn(Turret turret) throws InterruptedException {
        turret.teachingMode(true);
        if (!confirm("舵机已泄力。手动回到右端标记，A 核对往返后的融合零位。", () -> {
            turret.sample(0.025);
            telemetry.addData("相对右端", "%+.2f° (有效传感 %d/4)",
                    Math.toDegrees(turret.angle), turret.activeSensorCount());
        })) return;
        turret.sample(0.025);
        double drift = Math.abs(Math.toDegrees(turret.angle));
        telemetry.log().add(drift <= 2.5 ? "右端零位误差 %.2f°" :
                "右端偏差 %.2f°，请检查舵机齿隙或模拟电位器固定。", drift);
    }

    private boolean center(Turret turret) throws InterruptedException {
        turret.teachingMode(true);
        while (confirm("舵机已泄力，将云台移到行程中间并移开手。A 开始开环辨识与摩擦校准。", () -> {
            turret.sample(0.025);
            telemetry.addData("行程比例", "%.0f%% (有效传感 %d/4)",
                    100 * turret.angle / turret.span(), turret.activeSensorCount());
        })) {
            turret.sample(0.025);
            if (turret.encoderReady() && Math.abs(turret.angle - turret.span() / 2) < turret.span() * 0.17) {
                turret.teachingMode(false);
                return true;
            }
            telemetry.log().add("当前角度不在中央（%.1f°），请摆至中央附近再按 A。", Math.toDegrees(turret.angle));
        }
        turret.teachingMode(false);
        return false;
    }
}
