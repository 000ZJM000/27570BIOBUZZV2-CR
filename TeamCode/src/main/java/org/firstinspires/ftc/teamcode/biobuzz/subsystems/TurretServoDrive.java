package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig.ServoCalib;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/**
 * Actuator allocation layer for 4 parallel continuous-rotation (CR) servos (ST1..ST4).
 * Configured as {@link Servo} / {@link PwmControl} (ServoImplEx) so individual servos can
 * be cleanly freewheeled via {@code setPwmDisable()} during Stage 1/2/3 auto-calibration.
 */
public final class TurretServoDrive {
    private final Servo[] servos = new Servo[TurretServoConfig.COUNT];
    private final PwmControl[] pwms = new PwmControl[TurretServoConfig.COUNT];
    private final boolean[] pwmEnabled = new boolean[TurretServoConfig.COUNT];
    private final double[] lastPositions = new double[TurretServoConfig.COUNT];
    private TurretServoConfig config;
    private int configuredCount;
    private boolean responding = true;
    private double lastCommand;

    public TurretServoDrive(HardwareMap map, TurretServoConfig config) {
        this.config = config != null ? config.copy() : TurretServoConfig.defaults();
        PwmControl.PwmRange range = new PwmControl.PwmRange(
                RobotConfig.TURRET_PWM_MIN_US,
                RobotConfig.TURRET_PWM_MAX_US,
                RobotConfig.TURRET_PWM_FRAME_US);
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            String name = this.config.servos[i] != null ? this.config.servos[i].name : RobotConfig.TURRET_SERVOS[i];
            Servo servo = map.tryGet(Servo.class, name);
            servos[i] = servo;
            if (servo != null) {
                configuredCount++;
                if (servo instanceof PwmControl) {
                    pwms[i] = (PwmControl) servo;
                    try {
                        pwms[i].setPwmRange(range);
                    } catch (RuntimeException ignored) {
                        // Some controllers may keep default PWM frame.
                    }
                }
            }
            lastPositions[i] = this.config.servos[i].neutralPos;
        }
        disableAll();
    }

    public void setConfig(TurretServoConfig config) {
        if (config != null) this.config = config.copy();
    }

    public TurretServoConfig config() {
        return config;
    }

    public int configuredCount() {
        return configuredCount;
    }

    public boolean hasHardware() {
        return configuredCount >= 1;
    }

    public boolean responding() {
        return responding && configuredCount >= 1;
    }

    public double lastCommand() {
        return lastCommand;
    }

    public double[] lastPositions() {
        return lastPositions.clone();
    }

    public boolean isPwmSupported(int idx) {
        return idx >= 0 && idx < TurretServoConfig.COUNT && pwms[idx] != null;
    }

    public void disableAll() {
        boolean ok = configuredCount >= 1;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (servos[i] == null) continue;
            try {
                if (pwms[i] != null) {
                    pwms[i].setPwmDisable();
                    pwmEnabled[i] = false;
                } else {
                    servos[i].setPosition(config.servos[i].neutralPos);
                    pwmEnabled[i] = true;
                }
                lastPositions[i] = config.servos[i].neutralPos;
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
        lastCommand = 0.0;
    }

    public void enableAll() {
        boolean ok = configuredCount >= 1;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (servos[i] == null || !config.servos[i].enabled) continue;
            try {
                double neutral = config.servos[i].neutralPos;
                servos[i].setPosition(neutral);
                lastPositions[i] = neutral;
                if (pwms[i] != null && !pwmEnabled[i]) {
                    pwms[i].setPwmEnable();
                }
                pwmEnabled[i] = true;
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
    }

    public void enableSingle(int idx) {
        boolean ok = idx >= 0 && idx < TurretServoConfig.COUNT && servos[idx] != null;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (servos[i] == null) continue;
            try {
                if (i == idx) {
                    double neutral = config.servos[i].neutralPos;
                    servos[i].setPosition(neutral);
                    lastPositions[i] = neutral;
                    if (pwms[i] != null) pwms[i].setPwmEnable();
                    pwmEnabled[i] = true;
                } else {
                    if (pwms[i] != null) {
                        pwms[i].setPwmDisable();
                        pwmEnabled[i] = false;
                    } else {
                        servos[i].setPosition(config.servos[i].neutralPos);
                        pwmEnabled[i] = true;
                    }
                    lastPositions[i] = config.servos[i].neutralPos;
                }
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
        lastCommand = 0.0;
    }

    public void writeSingleRawPosition(int idx, double pos01) {
        if (idx < 0 || idx >= TurretServoConfig.COUNT || servos[idx] == null) {
            responding = false;
            return;
        }
        double clamped = Maths.clip(pos01, 0.0, 1.0);
        try {
            if (pwms[idx] != null && !pwmEnabled[idx]) {
                pwms[idx].setPwmEnable();
                pwmEnabled[idx] = true;
            }
            servos[idx].setPosition(clamped);
            lastPositions[idx] = clamped;
            responding = true;
        } catch (RuntimeException unavailable) {
            responding = false;
        }
    }

    public void holdNeutral() {
        writeUnified(0.0);
    }

    public void writeUnified(double logicalCommand) {
        if (!Double.isFinite(logicalCommand)) logicalCommand = 0.0;
        double u = Maths.clip(logicalCommand, -1.0, 1.0);
        double compFrac = Maths.clip(RobotConfig.TURRET_DEADBAND_COMP_FRACTION, 0.0, 1.0);
        double knee = Maths.clip(RobotConfig.TURRET_DEADBAND_KNEE, 0.005, 0.25);
        boolean ok = configuredCount >= 1;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            ServoCalib sc = config.servos[i];
            if (servos[i] == null || sc == null || !sc.enabled) continue;
            double pos = mapCommandToServoPosition(u, sc, compFrac, knee);
            try {
                if (pwms[i] != null && !pwmEnabled[i]) {
                    servos[i].setPosition(sc.neutralPos);
                    pwms[i].setPwmEnable();
                    pwmEnabled[i] = true;
                }
                servos[i].setPosition(pos);
                lastPositions[i] = pos;
            } catch (RuntimeException unavailable) {
                ok = false;
            }
        }
        responding = ok;
        lastCommand = u;
    }

    /**
     * Pure-Java calibrated allocation mapping from unified actuator command [-1, 1]
     * to individual CR servo position [0, 1], with chatter-free deadband compensation.
     */
    public static double mapCommandToServoPosition(double u, ServoCalib s, double compFrac, double knee) {
        if (!Double.isFinite(u) || Math.abs(u) < 1e-4) {
            return s.neutralPos;
        }
        double clampedU = Maths.clip(u, -1.0, 1.0);
        int sign = clampedU > 0.0 ? 1 : -1;
        double mag = Math.abs(clampedU);
        double dead = sign > 0 ? s.deadbandPos : s.deadbandNeg;
        int dirSigned = sign * (s.polarity >= 0 ? 1 : -1);
        double maxHalf = dirSigned > 0 ? (1.0 - s.neutralPos) : s.neutralPos;
        double effDead = Maths.clip(dead * compFrac, 0.0, 0.5 * maxHalf);
        double safeKnee = Maths.clip(knee, 0.005, 0.25);
        double delta;
        if (mag < safeKnee) {
            delta = (mag / safeKnee) * effDead;
        } else {
            delta = effDead + ((mag - safeKnee) / (1.0 - safeKnee)) * Math.max(0.0, maxHalf - effDead) * s.gainScale;
        }
        return Maths.clip(s.neutralPos + dirSigned * delta, 0.0, 1.0);
    }
}
