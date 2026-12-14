package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig;
import org.firstinspires.ftc.teamcode.biobuzz.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.firstinspires.ftc.teamcode.biobuzz.localization.PinpointPose;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.Brake;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.Friction;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.NonlinearJumpRamp;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.Observer;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.Plant;
import org.firstinspires.ftc.teamcode.biobuzz.subsystems.TurretModels.Range;

/**
 * 360-degree 4xCR Servo parallel turret controller with staggered 4-channel analog sensor fusion,
 * forced 0.2s C1 nonlinear position-jump ramp, delay-aware 2-state Kalman observer, and forward-zero lock.
 */
public final class Turret {
    private static final double OUTPUT_LIMIT = RobotConfig.TURRET_MAX_POWER;
    private static final double OBSERVER_RESET_RATE = 38.0; // rad/s
    private static final double OUT_OF_TRAVEL_MARGIN = Math.toRadians(20.0);
    private static final double SOFT_HOME_MIN_SECONDS = 0.12;
    private static final double SOFT_HOME_STALL_SECONDS = 0.16;
    private static final double SOFT_HOME_TIMEOUT_SECONDS = 4.50;
    private static final double SOFT_HOME_STALL_RATE = 0.12;
    private static final double SOFT_HOME_MIN_CMD = 0.18;
    private static final double SOFT_HOME_MAX_CMD = 0.30;

    public enum SoftHomeResult { RUNNING, SUCCEEDED, FAILED }

    private enum ControlMode { IDLE, AIM, LOCK_FORWARD, DIRECT }

    private final BatteryVoltage battery;
    private final TurretServoConfig servoConfig;
    private final TurretSensorFusion sensors;
    private final TurretServoDrive drive;
    private Friction friction;
    private Plant plant;
    private double[] coupling;
    private final Range range;
    private final boolean savedPid;
    private final double shotAimTolerance;
    private final Observer observer = new Observer();
    private final NonlinearJumpRamp jumpRamp = new NonlinearJumpRamp();
    private Maths.Pid pid;
    private double[] gains;
    private double appliedPower, actualDuty, brakeDuty, controlTarget;
    private boolean holding;
    private double initPhaseRad = Double.NaN;
    private double lastSampleAngleRad;
    private boolean homed, sensorFresh, fieldTracking, outOfTravel, softHoming, freewheeling;
    private double softHomeElapsed, softHomeStallSeconds, softHomeLastAngle;
    private double sensorAge, stillSeconds;
    private double previousCoupledRate, coupledAcceleration, filteredStick;
    private double worldBearing = Double.NaN, localHold = Double.NaN;
    private double previousTargetRate;
    private int trackedGoal;
    private ControlMode controlMode = ControlMode.IDLE;

    public double angle, speed, target, worldError;

    public Turret(HardwareMap map, CalibrationStore store) {
        this(map, store, new BatteryVoltage(map));
    }

    public Turret(HardwareMap map, CalibrationStore store, BatteryVoltage battery) {
        this.battery = battery;
        this.servoConfig = TurretServoConfig.load(store);
        this.sensors = new TurretSensorFusion(map, servoConfig);
        this.drive = new TurretServoDrive(map, servoConfig);
        this.plant = Plant.load(store);
        this.friction = new Friction(store, plant);
        setCoupling(store.read(CalibrationStore.TURRET_COUPLED_DYNAMICS, 0, 0, 0, 0));
        this.range = new Range(span());

        double[] legacyPid = store.readExact(CalibrationStore.TURRET_PID, 3);
        boolean hasCfgPid = servoConfig.controller != null && servoConfig.controller.calibrated
                && validPidGains(new double[]{servoConfig.controller.kP, servoConfig.controller.kI, servoConfig.controller.kD});
        boolean hasLegacyPid = validPidGains(legacyPid);
        this.savedPid = hasCfgPid || hasLegacyPid;
        if (hasCfgPid) {
            setPidGains(new double[]{servoConfig.controller.kP, servoConfig.controller.kI, servoConfig.controller.kD});
        } else if (hasLegacyPid) {
            setPidGains(legacyPid);
        } else {
            setPidGains(plant.pidSeed(plant.baseline()));
        }

        double cfgSteady = (servoConfig.controller != null && servoConfig.controller.calibrated)
                ? servoConfig.controller.steadyErrorRad : -1.0;
        double legacySteady = store.read(CalibrationStore.TURRET_PID_STEADY_ERROR, -1)[0];
        double steadyError = cfgSteady >= 0 ? cfgSteady : (hasLegacyPid ? legacySteady : -1.0);
        shotAimTolerance = steadyError >= 0
                ? Maths.clip(1.35 * steadyError + Math.toRadians(0.5), Math.toRadians(2), Math.toRadians(6))
                : Math.toRadians(3);
    }

    private static boolean validPidGains(double[] g) {
        return g != null && g.length == 3 && Maths.finite(g)
                && g[0] >= 0 && g[1] >= 0 && g[2] >= 0 && (g[0] > 0 || g[1] > 0 || g[2] > 0);
    }

    public TurretServoConfig servoConfig() { return servoConfig; }
    public TurretSensorFusion sensorFusion() { return sensors; }
    public TurretServoDrive servoDrive() { return drive; }

    public void installPlant(Plant model) {
        plant = model;
        friction = new Friction(model);
        tune(model.baseline());
        stop();
    }

    public void tune(double bandwidthScale) {
        setPidGains(plant.pidSeed(bandwidthScale));
    }

    public void setPidGains(double[] gains) {
        this.gains = gains.clone();
        pid = new Maths.Pid(this.gains);
    }

    public double[] pidGains() { return gains.clone(); }
    public boolean usesSavedPid() { return savedPid; }
    public boolean plantIdentified() { return plant.identified(); }
    public boolean hasFrictionMap() { return friction.measured(); }

    public double frictionDuty(double angle, int direction, double speed) {
        return friction.duty(angle, span(), direction, speed);
    }

    public double velocityGain(int direction) { return friction.velocityGain(direction); }
    public double[] coupling() { return coupling.clone(); }

    public void setCoupling(double[] model) {
        coupling = model.clone();
        for (int i = 0; i < 4; i += 2) {
            if (!(coupling[i] > 0 && coupling[i + 1] >= 0)) coupling[i] = coupling[i + 1] = 0;
        }
    }

    public boolean calibrated() {
        return servoConfig.hardwareCalibrated
                && servoConfig.geometryValid()
                && servoConfig.sensorsValid()
                && servoConfig.servosValid()
                && sensors.hasHardware()
                && drive.hasHardware();
    }

    public double span() { return servoConfig.spanRad; }
    public double homePhaseRad() { return sensors.homePhaseRad(); }
    public double lastPhaseRad() { return sensors.unwrappedPhaseRad(); }
    public boolean isHomed() { return homed; }
    public boolean isAbsoluteCapable() { return sensors.isAbsoluteCapable(); }
    public boolean outOfTravel() { return outOfTravel; }
    public boolean softHoming() { return softHoming; }
    public int activeSensorCount() { return sensors.activeSensorCount(); }
    public double[] rawVoltages() { return sensors.rawVoltages(); }
    public boolean isRamping() { return jumpRamp.isActive(); }
    public double rampedTarget() { return jumpRamp.rampedTarget(); }
    public boolean encoderReady() { return homed && sensorFresh; }
    public boolean encoderFault() { return calibrated() && (!homed || sensorAge >= 0.10); }
    public boolean motorResponding() { return drive.responding(); }
    public double boreRelative() { return Maths.wrap(angle - servoConfig.forwardRad); }

    public double forwardAngle() {
        return Maths.clip(servoConfig.forwardRad, RobotConfig.TURRET_MARGIN,
                Math.max(RobotConfig.TURRET_MARGIN, span() - RobotConfig.TURRET_MARGIN));
    }

    public double previewAngle(double bearing) {
        double next = bearing + servoConfig.forwardRad;
        next += Maths.TURN * Math.ceil((RobotConfig.TURRET_MARGIN - next) / Maths.TURN);
        return next <= span() - RobotConfig.TURRET_MARGIN ? next : Double.NaN;
    }

    public double initRelativeAngle() {
        if (!sensors.sample()) return Double.NaN;
        double phase = sensors.unwrappedPhaseRad();
        if (!Double.isFinite(initPhaseRad)) initPhaseRad = phase;
        return (phase - initPhaseRad) / Math.max(0.1, servoConfig.sensorGearRatio);
    }

    /** Verifies whether an inherited home phase is physically plausible. */
    public boolean isInheritedHomePlausible(double savedHomePhaseRad, boolean hasLast, double lastKnownPhaseRad) {
        if (!calibrated() || !Double.isFinite(savedHomePhaseRad)) return false;
        if (!sensors.sample()) return false;
        double currentPhase = sensors.unwrappedPhaseRad();
        if (hasLast && Double.isFinite(lastKnownPhaseRad)) {
            currentPhase += Maths.TURN * Math.round((lastKnownPhaseRad - currentPhase) / Maths.TURN);
        }
        double angleRad = (currentPhase - savedHomePhaseRad) / Math.max(0.1, servoConfig.sensorGearRatio);
        if (!Double.isFinite(angleRad) || angleRad < -Math.toRadians(25)
                || angleRad > span() + Math.toRadians(25)) {
            RobotLog.ww("BioBuzzTurret",
                    "Inherited home rejected (out of range): phase=%.2f home=%.2f angle=%.1f deg",
                    currentPhase, savedHomePhaseRad, Math.toDegrees(angleRad));
            return false;
        }
        return true;
    }

    public void homeAtRight() {
        if (!sensors.sample()) {
            homed = sensorFresh = false;
            return;
        }
        if (sensors.isAbsoluteCapable() && sensors.homeFromAbsolute()) {
            finishHome();
            return;
        }
        sensors.homeHere();
        finishHome();
    }

    public void homeAtRight(double savedHomePhaseRad) {
        homeAtRight(savedHomePhaseRad, false, savedHomePhaseRad);
    }

    public void homeAtRight(double savedHomePhaseRad, boolean hasLast, double lastKnownPhaseRad) {
        if (!sensors.sample() || !Double.isFinite(savedHomePhaseRad)) {
            homed = sensorFresh = false;
            return;
        }
        sensors.homeWithPhase(savedHomePhaseRad, hasLast, lastKnownPhaseRad);
        finishHome();
    }

    private void finishHome() {
        homed = true;
        outOfTravel = false;
        softHoming = false;
        softHomeElapsed = softHomeStallSeconds = 0.0;
        sensorFresh = sensors.isValid();
        sensorAge = 0.0;
        angle = sensors.turretAngleRad();
        lastSampleAngleRad = angle;
        speed = 0.0;
        observer.reset(angle, 0.0);
        stop();
    }

    public boolean startSoftHome() {
        if (!calibrated()) return false;
        if (!sensors.sample()) return false;
        stop();
        drive.enableAll();
        freewheeling = false;
        lastSampleAngleRad = sensors.turretAngleRad();
        softHomeLastAngle = lastSampleAngleRad;
        sensorFresh = true;
        sensorAge = 0.0;
        softHoming = true;
        softHomeElapsed = 0.0;
        softHomeStallSeconds = 0.0;
        RobotLog.ii("BioBuzzTurret", "Soft right-stop homing started (angle=%.1f deg)", Math.toDegrees(lastSampleAngleRad));
        return true;
    }

    public void cancelSoftHome() {
        if (softHoming) {
            softHoming = false;
            stop();
        }
    }

    public SoftHomeResult updateSoftHome(double dt) {
        if (!softHoming || !calibrated()) {
            softHoming = false;
            return SoftHomeResult.FAILED;
        }
        softHomeElapsed += dt;
        if (!sensorFresh && sensorAge >= 0.30) {
            RobotLog.ww("BioBuzzTurret", "Soft right-stop homing aborted: analog sensors unreadable (age=%.0f ms)",
                    1000 * sensorAge);
            softHoming = false;
            stop();
            return SoftHomeResult.FAILED;
        }
        double cmd = Maths.clip(frictionDuty(0, -1, 0) + Math.min(0.14, plant.kV(-1) * 2.5),
                SOFT_HOME_MIN_CMD, SOFT_HOME_MAX_CMD);
        writePower(-cmd);
        if (!motorResponding() || softHomeElapsed >= SOFT_HOME_TIMEOUT_SECONDS) {
            RobotLog.ww("BioBuzzTurret", "Soft right-stop homing timed out or servo fault (%.2f s, ok=%b)",
                    softHomeElapsed, motorResponding());
            softHoming = false;
            stop();
            return SoftHomeResult.FAILED;
        }
        double deltaRad = Math.abs(angle - softHomeLastAngle);
        softHomeLastAngle = angle;
        double instantRate = deltaRad / Math.max(dt, 0.001);
        if (softHomeElapsed >= SOFT_HOME_MIN_SECONDS && sensorFresh
                && Math.max(instantRate, Math.abs(speed)) <= SOFT_HOME_STALL_RATE) {
            softHomeStallSeconds += dt;
            if (softHomeStallSeconds >= SOFT_HOME_STALL_SECONDS) {
                softHoming = false;
                sensors.homeHere();
                finishHome();
                RobotLog.ii("BioBuzzTurret", "Soft right-stop homing succeeded: homePhase=%.3f (%.2f s)",
                        homePhaseRad(), softHomeElapsed);
                return SoftHomeResult.SUCCEEDED;
            }
        } else {
            softHomeStallSeconds = 0.0;
        }
        return SoftHomeResult.RUNNING;
    }

    public void sample(double dt) {
        double now = Maths.time();
        battery.update(now);
        if (!homed && !softHoming) return;
        double wasStillFor = stillSeconds;
        stillSeconds = 0.0;
        sensorAge += dt;
        boolean consecutive = sensorFresh;
        sensorFresh = false;
        if (!sensors.sample()) return;

        double nextAngle = sensors.turretAngleRad();
        double stepDt = Math.max(sensorAge, 0.001);
        double change = nextAngle - lastSampleAngleRad;
        double measuredSpeed = change / stepDt;
        lastSampleAngleRad = nextAngle;
        sensorFresh = true;
        sensorAge = 0.0;
        if (homed) {
            angle = nextAngle;
            outOfTravel = angle < -OUT_OF_TRAVEL_MARGIN || angle > span() + OUT_OF_TRAVEL_MARGIN;
        }
        if (stepDt > 0.25 || Math.abs(measuredSpeed) > OBSERVER_RESET_RATE) {
            if (homed) {
                RobotLog.ww("BioBuzzTurret",
                        "Large sensor step accepted (observer reset): angle=%.1f deg delta=%+.1f deg dt=%.0f ms",
                        Math.toDegrees(angle), Math.toDegrees(change), 1000 * stepDt);
                observer.reset(angle, 0.0);
                pid.reset();
            }
            speed = 0.0;
            return;
        }
        speed += stepDt / (0.026 + stepDt) * (measuredSpeed - speed);
        if (homed) {
            if (consecutive && stepDt <= RobotConfig.SHOT_TURRET_STILL_SECONDS
                    && Math.max(Math.abs(measuredSpeed), Math.abs(speed)) <= RobotConfig.SHOT_TURRET_STILL_RATE) {
                stillSeconds = wasStillFor + stepDt;
            }
            int direction = Math.abs(speed) > 0.13 ? (speed >= 0 ? 1 : -1) : (appliedPower >= 0 ? 1 : -1);
            double drag = frictionDuty(angle, direction, speed);
            if (Math.abs(speed) < 0.13) drag = Math.min(drag, Math.abs(appliedPower));
            observer.update(now, angle, speed, stepDt, appliedPower, direction * drag,
                    plant.kV(direction), plant.timeConstant(direction),
                    plant.delay(direction), sensors.fusedNoiseStdRad());
        }
    }

    /** Actively returns the turret to chassis forward (boreRelative = 0) with forced 0.2s ramp on mode entry. */
    public void lockAtForward(double dt) {
        if (!calibrated() || !homed) {
            stop();
            return;
        }
        if (controlMode != ControlMode.LOCK_FORWARD) {
            jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
            pid.reset();
            holding = false;
            controlMode = ControlMode.LOCK_FORWARD;
        }
        worldBearing = Double.NaN;
        localHold = Double.NaN;
        fieldTracking = false;
        trackedGoal = 0;
        range.reset();
        previousCoupledRate = coupledAcceleration = filteredStick = 0.0;
        double forwardTarget = forwardAngle();
        target = forwardTarget;
        worldError = Maths.wrap(forwardTarget - angle);
        control(forwardTarget, 0.0, dt);
    }

    public boolean atForwardZero() {
        return calibrated() && encoderReady() && motorResponding()
                && Math.abs(boreRelative()) <= RobotConfig.SHOT_AIM_TOLERANCE;
    }

    public void aim(PinpointPose pose, int goalNumber, double bearing, double lineRate,
                    double yawTrim, double stick, double dt) {
        if (!calibrated() || !homed) {
            stop();
            return;
        }
        if (controlMode != ControlMode.AIM) {
            jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
            pid.reset();
            holding = false;
            controlMode = ControlMode.AIM;
        }
        fieldTracking = pose.headingUsable();
        if (!fieldTracking) {
            if (!Double.isFinite(localHold)) {
                localHold = Maths.clip(angle, 0.0, span());
                range.reset();
                pid.reset();
                holding = false;
                jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
            }
            previousCoupledRate = coupledAcceleration = filteredStick = 0.0;
            target = localHold;
            control(localHold, 0.0, dt);
            return;
        }
        localHold = Double.NaN;
        double actualBearing = pose.heading + boreRelative();
        if (!Double.isFinite(worldBearing)) worldBearing = actualBearing - yawTrim;

        double stabilized = worldBearing + yawTrim - pose.heading + servoConfig.forwardRad;
        if (goalNumber != 0 && trackedGoal != goalNumber) {
            trackedGoal = goalNumber;
            range.reset();
            pid.reset();
            jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
        }
        double correction = goalNumber == 0 ? 0.0 : Maths.wrap(bearing - worldBearing);
        worldBearing = Maths.wrap(worldBearing + correction);
        double goalRate = goalNumber == 0 ? 0.0 : Maths.clip(lineRate, -5.0, 5.0);
        double relativeRate = goalRate - pose.yawRate;
        int toward = relativeRate >= 0 ? 1 : -1;
        double lookahead = Maths.clip(0.08 + 0.5 * plant.delay(toward), 0.08, 0.16)
                * Math.max(0.0, RobotConfig.TURRET_REWIND_LOOKAHEAD_SCALE);
        boolean wasRewinding = range.rewinding;
        double lead = Maths.clip(goalRate * plant.delay(toward), -Math.toRadians(10), Math.toRadians(10));
        target = range.target(stabilized + correction + lead, angle, relativeRate, lookahead);
        worldError = Maths.wrap(worldBearing + yawTrim - actualBearing);
        if (range.rewinding != wasRewinding) {
            pid.reset();
            holding = false;
            jumpRamp.trigger(angle, RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS);
        }
        boolean tracking = range.rewinding ? range.rewindTargetMoves() : range.reachable;
        double desiredRate = tracking ? relativeRate : 0.0;
        double rate = -pose.yawRate;
        double acceleration = Maths.clip((rate - previousCoupledRate) / Math.max(dt, 1e-3), -35.0, 35.0);
        coupledAcceleration += dt / (0.055 + dt) * (acceleration - coupledAcceleration);
        previousCoupledRate = rate;
        filteredStick += dt / (0.11 + dt) * (stick - filteredStick);
        double anticipatedRate = tracking ? 0.55 * (filteredStick - stick) : 0.0;
        controlInternal(target, desiredRate, tracking ? rate : 0.0, tracking ? coupledAcceleration : 0.0,
                anticipatedRate, 0.0, dt);
        if (range.rewinding && !range.predicted && pose.headingValid && encoderReady() && motorResponding()
                && Math.abs(target - angle) <= RobotConfig.SHOT_AIM_TOLERANCE
                && Math.abs(speed - desiredRate) < 0.32) {
            range.finishRewind();
        }
    }

    public boolean aimReady() { return aimReady(shotAimTolerance); }
    public double shotAimTolerance() { return shotAimTolerance; }

    public boolean aimReady(double tolerance) {
        return calibrated() && encoderReady() && motorResponding() && fieldTracking
                && range.reachable && !range.rewinding && !jumpRamp.isActive()
                && Math.abs(worldError) <= tolerance;
    }

    public boolean stableForShot() {
        return calibrated() && encoderReady() && motorResponding() && !jumpRamp.isActive()
                && stillSeconds >= RobotConfig.SHOT_TURRET_STILL_SECONDS;
    }

    public boolean rewinding() { return range.rewinding; }
    public boolean rewindPredicted() { return range.rewinding && range.predicted; }
    public boolean targetReachable() { return range.reachable; }
    public double output() { return appliedPower; }
    public double actualDuty() { return actualDuty; }
    public double observerBias() { return observer.bias; }
    public double brakeDuty() { return brakeDuty; }
    public double controlTarget() { return controlTarget; }

    public void control(double targetAngle, double targetRate, double dt) {
        if (controlMode != ControlMode.LOCK_FORWARD && controlMode != ControlMode.AIM) {
            controlMode = ControlMode.DIRECT;
        }
        controlInternal(targetAngle, targetRate, 0.0, 0.0, 0.0, 0.0, dt);
    }

    public void controlWithMeasuredBreakaway(double targetAngle, double targetRate, double breakaway, double dt) {
        if (controlMode != ControlMode.LOCK_FORWARD && controlMode != ControlMode.AIM) {
            controlMode = ControlMode.DIRECT;
        }
        controlInternal(targetAngle, targetRate, 0.0, 0.0, 0.0, breakaway, dt);
    }

    private void controlInternal(double targetAngle, double targetRate, double chassisRate, double chassisAcceleration,
                                 double anticipatedRate, double measuredBreakaway, double dt) {
        double safeDt = Maths.clip(dt, 0.001, 0.25);
        freewheeling = false;
        jumpRamp.update(targetAngle, targetRate, angle, safeDt);
        double activeTarget = jumpRamp.rampedTarget();
        double activeTargetRate = jumpRamp.rampedRate();
        controlTarget = activeTarget;

        double error = activeTarget - observer.angle;
        boolean quiet = !jumpRamp.isActive()
                && Math.abs(activeTargetRate) < 0.075
                && Math.abs(anticipatedRate) < 0.10
                && Math.abs(chassisAcceleration) < 0.7;
        boolean within = Math.abs(targetAngle - angle) < Math.toRadians(holding ? 1.40 : 0.90)
                && Math.abs(speed) < (holding ? 0.22 : 0.14);
        holding = quiet && within;
        if (holding) {
            pid.reset();
            brakeDuty = 0.0;
            previousTargetRate = 0.0;
            power(0.0);
            return;
        }

        double reference = Maths.clip(activeTargetRate, -RobotConfig.TURRET_MAX_RATE, RobotConfig.TURRET_MAX_RATE);
        double refAccel = Maths.clip((reference - previousTargetRate) / safeDt, -40.0, 40.0);
        previousTargetRate = reference;

        double demand = reference + error * 3.3;
        int direction = demand >= 0 ? 1 : -1;
        double referenceKv = velocityGain(reference == 0 ? direction : (reference > 0 ? 1 : -1));
        double ks = frictionDuty(angle, direction, speed);
        double frictionScale = Maths.clip(Math.abs(demand) / 0.11, 0.0, 1.0);
        double breakaway = Math.abs(speed) <= 0.12 && measuredBreakaway * direction > 0
                ? Math.abs(measuredBreakaway) : 0.0;
        double frictionPower = Math.copySign(Math.max(ks * frictionScale, breakaway), demand);

        double rateError = observer.velocity - reference;
        int brakeDirection = rateError >= 0 ? 1 : -1;
        brakeDuty = sensorFresh && !jumpRamp.isActive()
                ? Brake.duty(error, rateError, frictionPower, appliedPower,
                        plant.kV(brakeDirection), plant.timeConstant(brakeDirection), plant.delay(brakeDirection))
                : 0.0;
        double accelFf = plant.kA(direction) * refAccel;
        double feedforward = frictionPower + brakeDuty + referenceKv * reference + accelFf;

        double disturbanceRate = Math.abs(chassisRate) > 0.10 ? chassisRate : anticipatedRate;
        int side = Friction.side(Math.abs(disturbanceRate) > 0.10
                ? (disturbanceRate > 0 ? 1 : -1) : direction);
        double fittedKv = coupling[side * 2];
        double fittedKa = coupling[side * 2 + 1];
        double velocityCorrection = fittedKv > 0 ? (fittedKv - referenceKv) * chassisRate : 0.0;
        if (fittedKv <= 0) {
            int chassisDirection = side == 0 ? 1 : -1;
            fittedKa = plant.kA(chassisDirection);
        }
        feedforward += Maths.clip(velocityCorrection + (fittedKv > 0 ? fittedKv : referenceKv) * anticipatedRate
                + fittedKa * chassisAcceleration, -0.50, 0.50);

        double low = -powerLimit(-1), high = powerLimit(1);
        double maxStep = jumpRamp.maxCommandStep(safeDt);
        double lower = Maths.clip(appliedPower - maxStep, low, high);
        double upper = Maths.clip(appliedPower + maxStep, low, high);
        power(pid.update(error, rateError, feedforward, safeDt, lower, upper,
                Math.abs(brakeDuty) < 0.045));
    }

    public void power(double logicalCommand) {
        double clipped = Maths.clip(logicalCommand, -powerLimit(-1), powerLimit(1));
        writePower(clipped);
    }

    public double powerLimit(int direction) {
        if (!homed || !calibrated() || sensorAge >= 0.10) return 0.0;
        double remaining = direction > 0 ? span() - angle : angle;
        double horizon = Maths.clip(0.5 * plant.timeConstant(direction) + plant.delay(direction), 0.08, 0.30);
        double stoppingAllowance = Math.max(0.0, direction * speed) * horizon;
        double usable = remaining - RobotConfig.TURRET_MARGIN - stoppingAllowance;
        double available = RobotConfig.TURRET_VOLTAGE_COMPENSATION
                ? battery.nominal(OUTPUT_LIMIT) : OUTPUT_LIMIT;
        double taper = available * Maths.clip(usable / Math.toRadians(12.0), 0.0, 1.0);
        double breakaway = Math.min(available, frictionDuty(angle, direction, 0.0) + 0.035);
        double limit = Math.max(taper, breakaway * Maths.clip(usable / RobotConfig.SHOT_AIM_TOLERANCE, 0.0, 1.0));
        return sensorFresh ? limit : Math.min(limit, 0.15);
    }

    /** True freewheel via setPwmDisable() when free=true; active neutral hold when free=false. */
    public void teachingMode(boolean free) {
        stop();
        freewheeling = free;
        if (free) {
            drive.disableAll();
        } else {
            drive.enableAll();
            drive.holdNeutral();
        }
    }

    public boolean isFreewheeling() { return freewheeling; }

    private void writePower(double logicalCommand) {
        double now = Maths.time();
        double duty = RobotConfig.TURRET_VOLTAGE_COMPENSATION
                ? battery.duty(logicalCommand, OUTPUT_LIMIT)
                : Maths.clip(logicalCommand, -OUTPUT_LIMIT, OUTPUT_LIMIT);
        drive.writeUnified(duty);
        actualDuty = duty;
        if (drive.responding()) {
            appliedPower = RobotConfig.TURRET_VOLTAGE_COMPENSATION ? battery.nominal(actualDuty) : actualDuty;
            observer.recordCommand(now, appliedPower);
        }
    }

    public void stop() {
        if (freewheeling) {
            drive.disableAll();
        } else {
            drive.holdNeutral();
        }
        actualDuty = 0.0;
        if (drive.responding()) appliedPower = 0.0;
        brakeDuty = 0.0;
        previousTargetRate = 0.0;
        worldBearing = Double.NaN;
        localHold = Double.NaN;
        fieldTracking = false;
        trackedGoal = 0;
        controlMode = ControlMode.IDLE;
        previousCoupledRate = coupledAcceleration = filteredStick = 0.0;
        range.reset();
        jumpRamp.reset();
        holding = false;
        stillSeconds = 0.0;
        pid.reset();
        observer.reset(angle, speed);
    }
}
