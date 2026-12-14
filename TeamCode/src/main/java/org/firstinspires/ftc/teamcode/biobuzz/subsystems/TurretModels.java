package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import org.firstinspires.ftc.teamcode.biobuzz.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig.PlantParams;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/**
 * Turret physical models: CR-servo plant response, friction table, cable range,
 * predictive brake, forced 0.2s nonlinear jump ramp, and delay-aware 2-state Kalman observer.
 */
public final class TurretModels {
    private TurretModels() {}

    /** Per-direction command-to-velocity model identified from open-loop pulses / SysId. */
    public static final class Plant {
        // [breakaway+, rolling+, kV+, tau+, delay+, breakaway-, rolling-, kV-, tau-, delay-, baselineScale]
        private static final double[] DEFAULT = {
                0.06, 0.05, 0.14, 0.18, 0.035,
                0.06, 0.05, 0.14, 0.18, 0.035,
                0.85
        };
        private final double[] values;
        private final boolean identified;

        public Plant(double... values) {
            identified = valid(values);
            this.values = (identified ? values : DEFAULT).clone();
        }

        public static Plant load(CalibrationStore store) {
            TurretServoConfig cfg = TurretServoConfig.load(store);
            if (cfg.plant != null && cfg.plant.identified) {
                return fromPlantParams(cfg.plant);
            }
            return new Plant(store.readExact(CalibrationStore.TURRET_PLANT, DEFAULT.length));
        }

        public static Plant fromPlantParams(PlantParams p) {
            if (p == null) return new Plant();
            double tauPos = Math.max(0.015, p.kAPos / Math.max(1e-4, p.kVPos));
            double tauNeg = Math.max(0.015, p.kANeg / Math.max(1e-4, p.kVNeg));
            return new Plant(
                    Math.max(0.005, p.kSPos), Math.max(0.0, 0.85 * p.kSPos), p.kVPos, tauPos, p.delaySec,
                    Math.max(0.005, p.kSNeg), Math.max(0.0, 0.85 * p.kSNeg), p.kVNeg, tauNeg, p.delaySec,
                    p.baselineScale);
        }

        public PlantParams toPlantParams(String source) {
            PlantParams p = new PlantParams();
            p.kSPos = breakaway(1);
            p.kVPos = kV(1);
            p.kAPos = kA(1);
            p.kSNeg = breakaway(-1);
            p.kVNeg = kV(-1);
            p.kANeg = kA(-1);
            p.delaySec = Math.max(delay(1), delay(-1));
            p.baselineScale = baseline();
            p.identified = identified;
            p.source = source != null ? source : "on_robot";
            return p;
        }

        private static boolean valid(double[] values) {
            if (values == null || values.length != DEFAULT.length || !Maths.finite(values)) return false;
            for (int i : new int[]{0, 5}) {
                if (values[i] <= 0 || values[i] > 1 || values[i + 1] < 0 || values[i + 1] > 1
                        || values[i + 2] <= 0 || values[i + 3] <= 0 || values[i + 4] < 0) return false;
            }
            return values[10] > 0;
        }

        public boolean identified() { return identified; }
        private int side(int direction) { return direction > 0 ? 0 : 5; }
        public double breakaway(int direction) { return values[side(direction)]; }
        public double rolling(int direction) { return values[side(direction) + 1]; }
        public double kV(int direction) { return values[side(direction) + 2]; }
        public double timeConstant(int direction) { return values[side(direction) + 3]; }
        public double kA(int direction) { return kV(direction) * timeConstant(direction); }
        public double delay(int direction) { return values[side(direction) + 4]; }
        public double baseline() { return values[10]; }
        public double[] values() { return values.clone(); }

        /** Computes well-damped (zeta >= 0.85) initial PID gains scaled to the identified plant. */
        public double[] pidSeed(double bandwidthScale) {
            double tau = Math.max(timeConstant(1), timeConstant(-1));
            double kV = (kV(1) + kV(-1)) * 0.5;
            double delay = Math.max(delay(1), delay(-1));
            double omegaN = Math.min(4.5, Math.min(0.55 / (0.09 + delay), 0.90 / tau + 0.55));
            double rate = omegaN * Maths.clip(bandwidthScale, 0.48, 1.25);
            double fastPole = Math.max(2.1 * rate, 1.0 / tau - rate);
            double p = Maths.clip(tau * kV * rate * fastPole, 0.15, 6.0);
            double d = Maths.clip(Math.max(0.0, tau * kV * (rate + fastPole) - kV), 0.0, 0.45);
            double i = Maths.clip(0.10 * p, 0.01, 0.25);
            return new double[]{p, i, d};
        }
    }

    /** Directional friction sampled over the taught travel. */
    public static final class Friction {
        public static final int SECTORS = 12;
        private final double[] data;
        private final boolean measured;

        public Friction(CalibrationStore store) {
            this(store, Plant.load(store));
        }

        public Friction(CalibrationStore store, Plant plant) {
            double[] stored = store.readExact(CalibrationStore.TURRET_FRICTION_MAP, 2 + SECTORS * 4);
            measured = valid(stored);
            data = measured ? stored : uniform(plant);
        }

        public Friction(Plant plant) {
            data = uniform(plant);
            measured = false;
        }

        private static boolean valid(double[] data) {
            if (data == null || data[0] <= 0 || data[1] <= 0) return false;
            for (int i = 2; i < data.length; i++) if (data[i] < 0 || data[i] > 1) return false;
            return true;
        }

        public boolean measured() { return measured; }

        private static double[] uniform(Plant plant) {
            double[] fallback = new double[2 + SECTORS * 4];
            for (int direction : new int[]{1, -1}) {
                int side = side(direction);
                fallback[side] = plant.kV(direction);
                for (int sector = 0; sector < SECTORS; sector++) {
                    int i = index(sector, direction);
                    fallback[i] = plant.breakaway(direction);
                    fallback[i + 1] = plant.rolling(direction);
                }
            }
            return fallback;
        }

        public static int side(int direction) { return direction > 0 ? 0 : 1; }
        public static int index(int sector, int direction) { return 2 + 4 * sector + 2 * side(direction); }
        public double[] values() { return data.clone(); }
        public double velocityGain(int direction) { return data[side(direction)]; }

        public static double width(double span) {
            return (span - 2 * RobotConfig.TURRET_MARGIN) / SECTORS;
        }

        public static double center(int sector, double span) {
            return RobotConfig.TURRET_MARGIN + (sector + 0.5) * width(span);
        }

        public double duty(double angle, double span, int direction, double speed) {
            double bin = Maths.clip((angle - RobotConfig.TURRET_MARGIN) / width(span) - 0.5, 0, SECTORS - 1);
            int a = (int) bin, b = Math.min(a + 1, SECTORS - 1);
            int i = index(a, direction), j = index(b, direction);
            double fraction = bin - a;
            double moving = Maths.clip(Math.abs(speed) / 0.55, 0, 1);
            double start = data[i] + fraction * (data[j] - data[i]);
            double running = data[i + 1] + fraction * (data[j + 1] - data[i + 1]);
            return start + moving * (running - start);
        }
    }

    /** Soft travel limits and predictive wrap-around rewind planner. */
    public static final class Range {
        private final double low, high;
        private int direction;
        private boolean rewindTargetMoves;
        private double previousTarget = Double.NaN;
        public boolean rewinding, reachable, predicted;

        public Range(double span) {
            low = RobotConfig.TURRET_MARGIN;
            high = Math.min(span, Maths.TURN) - RobotConfig.TURRET_MARGIN;
        }

        public void reset() {
            finishRewind();
            reachable = false;
            previousTarget = Double.NaN;
        }

        public void finishRewind() {
            direction = 0;
            rewinding = predicted = rewindTargetMoves = false;
        }

        public boolean rewindTargetMoves() { return rewindTargetMoves; }

        public double target(double bearing, double current, double relativeRate, double lookahead) {
            double equivalent = equivalent(bearing);
            reachable = equivalent <= high;
            if (predicted) {
                double source = direction > 0 ? low : high;
                if (reachable && (equivalent - source) * direction > Math.PI) {
                    predicted = false;
                } else {
                    double acrossGap = -direction * Maths.wrap(bearing - source);
                    double rateAcrossGap = -direction * relativeRate;
                    double gap = Maths.TURN - (high - low);
                    if (rateAcrossGap <= 0.15 || acrossGap + rateAcrossGap * lookahead < gap - Math.toRadians(8)) {
                        finishRewind();
                        previousTarget = reachable ? equivalent : source;
                        return previousTarget;
                    }
                }
            }
            if (!rewinding) {
                double forecast = equivalent(bearing + relativeRate * lookahead);
                double nearCurrent = current + Maths.wrap(bearing - current);
                double edge = relativeRate > 0 ? high : low;
                boolean atEdge = Math.abs(current - edge) <= Math.toRadians(14)
                        && Math.abs(previousTarget - edge) <= Math.toRadians(14);
                boolean towardEdge = (nearCurrent - edge) * Math.signum(relativeRate) >= -Math.toRadians(5);
                boolean crosses = lookahead > 1e-4 && Math.abs(relativeRate) > 0.65 && atEdge && towardEdge
                        && forecast <= high && (edge - forecast) * Math.signum(relativeRate) > Math.PI;
                if (crosses) start(-Math.signum(relativeRate), true);
                else if (reachable && Math.abs(equivalent - previousTarget) > Math.PI
                        && Math.abs(equivalent - current) > Math.PI) {
                    start(Math.signum(equivalent - current), false);
                }
                if (!rewinding) {
                    double reference = Double.isFinite(previousTarget) ? previousTarget : current;
                    double nearReference = reference + Maths.wrap(bearing - reference);
                    previousTarget = reachable ? equivalent : Maths.clip(nearReference, low, high);
                    return previousTarget;
                }
            }
            double destination = direction > 0 ? high : low;
            double branch = destination + Maths.wrap(bearing - destination);
            if (reachable && (equivalent - destination) * direction > -Math.PI) branch = equivalent;
            rewindTargetMoves = branch > low && branch < high;
            previousTarget = Maths.clip(branch, low, high);
            return previousTarget;
        }

        private void start(double direction, boolean predicted) {
            this.direction = (int) direction;
            this.predicted = predicted;
            rewinding = true;
        }

        private double equivalent(double bearing) {
            double offset = (bearing - low) % Maths.TURN;
            return low + (offset < 0 ? offset + Maths.TURN : offset);
        }
    }

    /** Predictive braking feedforward based on identified plant delay and deceleration. */
    public static final class Brake {
        private static final double MAX_DUTY = 0.38;

        private Brake() {}

        public static double duty(double error, double relativeRate, double frictionDuty, double appliedDuty,
                                  double kV, double tau, double delay) {
            if (Math.abs(relativeRate) < 0.20 || (error * relativeRate < 0
                    && Math.abs(error) > Math.toRadians(2))) return 0;
            double speed = Math.abs(relativeRate);
            double reaction = Maths.clip(delay + 0.025 + Math.max(0, Math.copySign(1, relativeRate)
                    * appliedDuty) / 8, 0.025, 0.23);
            double deceleration = (0.16 + 0.65 * kV * speed) / Math.max(0.004, kV * tau);
            double stopping = reaction * speed + speed * speed / (2 * deceleration);
            double blend = Maths.clip((stopping - Math.abs(error)) / Math.max(0.02, 0.72 * stopping), 0, 1);
            double weight = blend * blend * (3 - 2 * blend) * Maths.clip((speed - 0.20) / 0.36, 0, 1);
            double brake = Math.min(MAX_DUTY, 0.055 + 0.65 * Math.abs(frictionDuty) + 0.78 * kV * speed);
            return -Math.copySign(weight * brake, relativeRate);
        }
    }

    /**
     * Mandatory 0.2s C1 raised-cosine ramp on nonlinear turret position changes
     * (step jumps, target switching, wrap-around rewind, or mode transitions),
     * while adding ZERO lag during smooth continuous tracking.
     */
    public static final class NonlinearJumpRamp {
        private boolean active;
        private boolean initialized;
        private double rampStartAngle;
        private double prevRawTarget;
        private double elapsed;
        private double duration = 0.20;
        private double rampedTarget;
        private double rampedRate;

        public void reset() {
            active = false;
            initialized = false;
            elapsed = 0.0;
        }

        public void trigger(double currentAngle, double durationSeconds) {
            duration = Math.max(0.05, durationSeconds);
            rampStartAngle = active ? rampedTarget : currentAngle;
            elapsed = 0.0;
            active = true;
            if (!initialized) {
                rampedTarget = currentAngle;
                rampedRate = 0.0;
            }
        }

        public void update(double rawTarget, double rawRate, double currentAngle, double dt) {
            update(rawTarget, rawRate, currentAngle, dt,
                    RobotConfig.TURRET_NONLINEAR_RAMP_SECONDS,
                    Math.toRadians(Math.max(1.0, RobotConfig.TURRET_NONLINEAR_JUMP_DEG)));
        }

        public void update(double rawTarget, double rawRate, double currentAngle, double dt,
                           double rampSeconds, double jumpThresholdRad) {
            double dur = Math.max(0.05, rampSeconds);
            double safeDt = Maths.clip(dt, 0.0005, 0.25);
            if (!initialized) {
                if (!active && Math.abs(rawTarget - currentAngle) > jumpThresholdRad) {
                    duration = dur;
                    rampStartAngle = currentAngle;
                    elapsed = 0.0;
                    active = true;
                }
                prevRawTarget = rawTarget;
                initialized = true;
            } else if (Math.abs(rawTarget - prevRawTarget) > jumpThresholdRad) {
                duration = dur;
                rampStartAngle = active ? rampedTarget : currentAngle;
                elapsed = 0.0;
                active = true;
            }
            prevRawTarget = rawTarget;

            if (active) {
                elapsed += safeDt;
                if (elapsed >= duration) {
                    active = false;
                    rampedTarget = rawTarget;
                    rampedRate = rawRate;
                } else {
                    double s = Maths.clip(elapsed / duration, 0.0, 1.0);
                    double alpha = 0.5 * (1.0 - Math.cos(Math.PI * s));
                    double dAlphaDt = (Math.PI / (2.0 * duration)) * Math.sin(Math.PI * s);
                    double delta = rawTarget - rampStartAngle;
                    rampedTarget = rampStartAngle + alpha * delta;
                    rampedRate = Maths.clip(dAlphaDt * delta + alpha * rawRate,
                            -RobotConfig.TURRET_MAX_RATE, RobotConfig.TURRET_MAX_RATE);
                }
            } else {
                rampedTarget = rawTarget;
                rampedRate = rawRate;
            }
        }

        public double maxCommandStep(double dt) {
            double safeDt = Maths.clip(dt, 0.0005, 0.25);
            return active ? Math.max(1e-3, safeDt / Math.max(0.05, duration)) : 12.0 * safeDt;
        }

        public boolean isActive() { return active; }
        public double rampedTarget() { return rampedTarget; }
        public double rampedRate() { return rampedRate; }
        public double progress() { return active ? Maths.clip(elapsed / Math.max(0.05, duration), 0.0, 1.0) : 1.0; }
    }

    /**
     * Delay-aware 2-state (angle, angular velocity) Kalman observer with command delay ring buffer.
     * Eliminates phase lag and derivative noise spikes from analog potentiometers.
     */
    public static final class Observer {
        private static final int BUFFER_SIZE = 32;
        private static final double MIN_MEASUREMENT_STD = 0.002;
        private final double[][] covariance = new double[2][2];
        private final double[][] transition = new double[2][2];
        private final double[][] work = new double[2][2];
        private final double[][] predicted = new double[2][2];
        private final double[] cmdTimes = new double[BUFFER_SIZE];
        private final double[] cmdValues = new double[BUFFER_SIZE];
        private int cmdHead;
        private int cmdCount;

        public double angle, velocity;
        public double bias; // Kept read-only at 0 for telemetry compatibility

        public void reset(double angle, double velocity) {
            this.angle = angle;
            this.velocity = velocity;
            this.bias = 0.0;
            covariance[0][0] = 0.004 * 0.004;
            covariance[0][1] = 0.0;
            covariance[1][0] = 0.0;
            covariance[1][1] = 0.15;
            cmdCount = 0;
            cmdHead = 0;
        }

        public void recordCommand(double now, double command) {
            if (!Double.isFinite(now) || !Double.isFinite(command)) return;
            cmdTimes[cmdHead] = now;
            cmdValues[cmdHead] = command;
            cmdHead = (cmdHead + 1) % BUFFER_SIZE;
            if (cmdCount < BUFFER_SIZE) cmdCount++;
        }

        public double delayedCommand(double queryTime, double fallback) {
            if (cmdCount == 0) return fallback;
            int oldest = (cmdHead - cmdCount + BUFFER_SIZE) % BUFFER_SIZE;
            if (queryTime <= cmdTimes[oldest]) return cmdValues[oldest];
            int newest = (cmdHead - 1 + BUFFER_SIZE) % BUFFER_SIZE;
            if (queryTime >= cmdTimes[newest]) return cmdValues[newest];
            for (int k = 0; k < cmdCount - 1; k++) {
                int i0 = (oldest + k) % BUFFER_SIZE;
                int i1 = (oldest + k + 1) % BUFFER_SIZE;
                double t0 = cmdTimes[i0], t1 = cmdTimes[i1];
                if (queryTime >= t0 && queryTime <= t1) {
                    double span = t1 - t0;
                    if (span <= 1e-6) return cmdValues[i1];
                    double frac = (queryTime - t0) / span;
                    return cmdValues[i0] + frac * (cmdValues[i1] - cmdValues[i0]);
                }
            }
            return fallback;
        }

        public void update(double measured, double measuredRate, double dt, double applied,
                           double friction, double kV, double tau) {
            update(Maths.time(), measured, measuredRate, dt, applied, friction, kV, tau, 0.0, 0.005);
        }

        public void update(double now, double measured, double measuredRate, double dt, double fallbackApplied,
                           double friction, double kV, double tau, double delaySec, double measNoiseStd) {
            if (dt > 0.25 || !Double.isFinite(measured)) {
                reset(Double.isFinite(measured) ? measured : angle,
                        Double.isFinite(measuredRate) ? measuredRate : 0.0);
                return;
            }
            double safeKv = Math.max(1e-3, kV);
            double safeTau = Math.max(0.01, tau);
            double uDelayed = delaySec > 1e-4 ? delayedCommand(now - delaySec, fallbackApplied) : fallbackApplied;
            double drive = uDelayed - friction;

            double decay = Math.exp(-dt / safeTau);
            double travel = safeTau * (1.0 - decay);
            double angleGain = (dt - travel) / safeKv;
            double rateGain = (1.0 - decay) / safeKv;

            angle += travel * velocity + angleGain * drive;
            velocity = decay * velocity + rateGain * drive;

            transition[0][0] = 1.0;
            transition[0][1] = travel;
            transition[1][0] = 0.0;
            transition[1][1] = decay;

            for (int i = 0; i < 2; i++) {
                for (int j = 0; j < 2; j++) {
                    work[i][j] = transition[i][0] * covariance[0][j] + transition[i][1] * covariance[1][j];
                }
            }
            for (int i = 0; i < 2; i++) {
                for (int j = 0; j < 2; j++) {
                    predicted[i][j] = work[i][0] * transition[j][0] + work[i][1] * transition[j][1];
                }
            }
            predicted[0][0] += 0.00004 * dt;
            predicted[1][1] += 0.65 * dt;

            double sigma = Math.max(MIN_MEASUREMENT_STD, Double.isFinite(measNoiseStd) ? measNoiseStd : 0.005);
            double rVar = sigma * sigma;
            double sVar = predicted[0][0] + rVar;
            double k0 = predicted[0][0] / sVar;
            double k1 = predicted[1][0] / sVar;
            double innovation = Maths.clip(measured - angle, -0.25, 0.25);

            angle += k0 * innovation;
            velocity += k1 * innovation;

            covariance[0][0] = predicted[0][0] - k0 * predicted[0][0];
            covariance[0][1] = predicted[0][1] - k0 * predicted[0][1];
            covariance[1][0] = predicted[1][0] - k1 * predicted[0][0];
            covariance[1][1] = predicted[1][1] - k1 * predicted[0][1];
        }
    }
}
