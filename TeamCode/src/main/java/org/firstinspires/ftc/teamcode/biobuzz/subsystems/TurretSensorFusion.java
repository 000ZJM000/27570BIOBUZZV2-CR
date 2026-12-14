package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig;
import org.firstinspires.ftc.teamcode.biobuzz.config.TurretServoConfig.SensorCalib;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

/**
 * 4-channel staggered Analog potentiometer sensor fusion for continuous 360+ degree turret angle.
 * Uses C1 raised-cosine deadzone edge fading, inverse-variance noise weighting, outlier consensus rejection,
 * and continuous multi-turn unwrapping.
 */
public final class TurretSensorFusion {
    private static final double OUTLIER_THRESHOLD_RAD = Math.toRadians(22.0);
    private static final double CONSENSUS_TOLERANCE_RAD = Math.toRadians(12.0);
    private static final double RAIL_MARGIN_V = 0.01;

    public static final class FusionSample {
        public final double fusedPhaseRad;
        public final int activeCount;
        public final int rejectedMask;
        public final double fusedNoiseStdRad;
        public final double[] channelPhasesRad;
        public final double[] channelWeights;
        public final boolean valid;

        public FusionSample(double fusedPhaseRad, int activeCount, int rejectedMask, double fusedNoiseStdRad,
                            double[] channelPhasesRad, double[] channelWeights, boolean valid) {
            this.fusedPhaseRad = fusedPhaseRad;
            this.activeCount = activeCount;
            this.rejectedMask = rejectedMask;
            this.fusedNoiseStdRad = fusedNoiseStdRad;
            this.channelPhasesRad = channelPhasesRad;
            this.channelWeights = channelWeights;
            this.valid = valid;
        }
    }

    private final AnalogInput[] analogs = new AnalogInput[TurretServoConfig.COUNT];
    private final double[] maxVoltages = new double[TurretServoConfig.COUNT];
    private final double[] lastRawVoltages = new double[TurretServoConfig.COUNT];
    private final double[] lastChannelPhases = new double[TurretServoConfig.COUNT];
    private final double[] lastChannelWeights = new double[TurretServoConfig.COUNT];
    private final int[] outlierRejections = new int[TurretServoConfig.COUNT];

    private TurretServoConfig config;
    private boolean initialized;
    private double lastFusedPhaseRad;
    private double unwrappedPhaseRad;
    private double homePhaseRad;
    private double turretAngleRad;
    private double fusedNoiseStdRad = 0.005;
    private int activeSensorCount;
    private int configuredChannelCount;
    private boolean valid;

    public TurretSensorFusion(HardwareMap map, TurretServoConfig config) {
        this.config = config != null ? config.copy() : TurretServoConfig.defaults();
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            String name = this.config.sensors[i] != null ? this.config.sensors[i].name : RobotConfig.TURRET_ANALOGS[i];
            AnalogInput input = map.tryGet(AnalogInput.class, name);
            analogs[i] = input;
            maxVoltages[i] = RobotConfig.TURRET_ANALOG_MAX_VOLTAGE;
            if (input != null) {
                configuredChannelCount++;
                try {
                    double maxV = input.getMaxVoltage();
                    if (Double.isFinite(maxV) && maxV > 1.0) maxVoltages[i] = maxV;
                } catch (RuntimeException ignored) {
                    maxVoltages[i] = RobotConfig.TURRET_ANALOG_MAX_VOLTAGE;
                }
            }
            lastRawVoltages[i] = Double.NaN;
        }
    }

    public void setConfig(TurretServoConfig config) {
        if (config != null) this.config = config.copy();
    }

    public TurretServoConfig config() {
        return config;
    }

    public boolean hasHardware() {
        return configuredChannelCount >= 2;
    }

    public int configuredChannelCount() {
        return configuredChannelCount;
    }

    public int activeSensorCount() {
        return activeSensorCount;
    }

    public boolean isValid() {
        return valid;
    }

    public boolean isInitialized() {
        return initialized;
    }

    public double unwrappedPhaseRad() {
        return unwrappedPhaseRad;
    }

    public double homePhaseRad() {
        return homePhaseRad;
    }

    public double turretAngleRad() {
        return turretAngleRad;
    }

    public double fusedNoiseStdRad() {
        return fusedNoiseStdRad;
    }

    public double[] rawVoltages() {
        return lastRawVoltages.clone();
    }

    public double[] channelPhases() {
        return lastChannelPhases.clone();
    }

    public double[] channelWeights() {
        return lastChannelWeights.clone();
    }

    public int[] outlierRejections() {
        return outlierRejections.clone();
    }

    public boolean isAbsoluteCapable() {
        return config.hardwareCalibrated && Math.abs(config.sensorGearRatio - 1.0) < 0.025;
    }

    public boolean readRawVoltages(double[] out) {
        if (out == null || out.length < TurretServoConfig.COUNT) return false;
        int ok = 0;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            double v = Double.NaN;
            if (analogs[i] != null) {
                try {
                    v = analogs[i].getVoltage();
                } catch (RuntimeException ignored) {
                    v = Double.NaN;
                }
            }
            out[i] = v;
            lastRawVoltages[i] = v;
            if (Double.isFinite(v)) ok++;
        }
        return ok >= 2;
    }

    public boolean sample() {
        double[] voltages = new double[TurretServoConfig.COUNT];
        if (!readRawVoltages(voltages)) {
            valid = false;
            activeSensorCount = 0;
            return false;
        }
        FusionSample fused = fuseVoltages(voltages, maxVoltages, config, -1,
                Math.toRadians(RobotConfig.TURRET_DEADZONE_FADE_DEG));
        System.arraycopy(fused.channelPhasesRad, 0, lastChannelPhases, 0, TurretServoConfig.COUNT);
        System.arraycopy(fused.channelWeights, 0, lastChannelWeights, 0, TurretServoConfig.COUNT);
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if ((fused.rejectedMask & (1 << i)) != 0) outlierRejections[i]++;
        }
        activeSensorCount = fused.activeCount;
        fusedNoiseStdRad = fused.fusedNoiseStdRad;
        if (!fused.valid) {
            valid = false;
            return false;
        }
        if (!initialized) {
            lastFusedPhaseRad = fused.fusedPhaseRad;
            unwrappedPhaseRad = fused.fusedPhaseRad;
            initialized = true;
        } else {
            double step = Maths.wrap(fused.fusedPhaseRad - lastFusedPhaseRad);
            unwrappedPhaseRad += step;
            lastFusedPhaseRad = fused.fusedPhaseRad;
        }
        turretAngleRad = (unwrappedPhaseRad - homePhaseRad) / Math.max(0.1, config.sensorGearRatio);
        valid = true;
        return true;
    }

    public void homeHere() {
        if (!initialized) sample();
        if (initialized) {
            homePhaseRad = unwrappedPhaseRad;
            turretAngleRad = 0.0;
        }
    }

    public void homeWithPhase(double savedHomePhaseRad) {
        homeWithPhase(savedHomePhaseRad, false, savedHomePhaseRad);
    }

    public void homeWithPhase(double savedHomePhaseRad, boolean hasLast, double lastKnownPhaseRad) {
        if (!initialized) sample();
        if (!initialized || !Double.isFinite(savedHomePhaseRad)) return;
        if (hasLast && Double.isFinite(lastKnownPhaseRad)) {
            unwrappedPhaseRad += Maths.TURN * Math.round((lastKnownPhaseRad - unwrappedPhaseRad) / Maths.TURN);
            lastFusedPhaseRad = Maths.wrap(unwrappedPhaseRad);
        }
        homePhaseRad = savedHomePhaseRad;
        turretAngleRad = (unwrappedPhaseRad - homePhaseRad) / Math.max(0.1, config.sensorGearRatio);
    }

    /**
     * When gear ratio == 1.0, each turret angle maps uniquely to a wrapped phase in [0, 2*pi).
     * Reconstructs exact angle near [0, spanRad] immediately after boot without touching the stop.
     */
    public boolean homeFromAbsolute() {
        if (!isAbsoluteCapable()) return false;
        if (!initialized && !sample()) return false;
        homePhaseRad = config.rightStopPhaseRad;
        double rel = Maths.wrap(unwrappedPhaseRad - homePhaseRad);
        if (rel < -Math.toRadians(20.0)) rel += Maths.TURN;
        unwrappedPhaseRad = homePhaseRad + rel;
        lastFusedPhaseRad = Maths.wrap(unwrappedPhaseRad);
        turretAngleRad = (unwrappedPhaseRad - homePhaseRad) / Math.max(0.1, config.sensorGearRatio);
        return true;
    }

    /** Computes circular fused phase using ONLY the 3 passive sensors (excluding activeIdx) for backlash measurement. */
    public FusionSample sampleExcluding(int excludeIdx) {
        double[] voltages = new double[TurretServoConfig.COUNT];
        readRawVoltages(voltages);
        return fuseVoltages(voltages, maxVoltages, config, excludeIdx,
                Math.toRadians(RobotConfig.TURRET_DEADZONE_FADE_DEG));
    }

    /** Pure-Java deterministic fusion core (no HardwareMap dependency, unit-testable). */
    public static FusionSample fuseVoltages(double[] voltages, TurretServoConfig cfg, int excludeIdx) {
        double[] maxV = {
                RobotConfig.TURRET_ANALOG_MAX_VOLTAGE,
                RobotConfig.TURRET_ANALOG_MAX_VOLTAGE,
                RobotConfig.TURRET_ANALOG_MAX_VOLTAGE,
                RobotConfig.TURRET_ANALOG_MAX_VOLTAGE
        };
        return fuseVoltages(voltages, maxV, cfg, excludeIdx,
                Math.toRadians(RobotConfig.TURRET_DEADZONE_FADE_DEG));
    }

    public static FusionSample fuseVoltages(double[] voltages, double[] maxVoltages, TurretServoConfig cfg,
                                            int excludeIdx, double fadeRad) {
        double[] phases = new double[TurretServoConfig.COUNT];
        double[] weights = new double[TurretServoConfig.COUNT];
        double[] sigmas = new double[TurretServoConfig.COUNT];
        int activeCandidates = 0;

        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            phases[i] = Double.NaN;
            weights[i] = 0.0;
            if (i == excludeIdx || voltages == null || i >= voltages.length) continue;
            SensorCalib s = cfg.sensors[i];
            if (s == null || !s.enabled) continue;
            double v = voltages[i];
            double mv = (maxVoltages != null && i < maxVoltages.length && Double.isFinite(maxVoltages[i]))
                    ? maxVoltages[i] : RobotConfig.TURRET_ANALOG_MAX_VOLTAGE;
            if (!Double.isFinite(v) || v < RAIL_MARGIN_V || v > mv - RAIL_MARGIN_V) continue;

            double spanV = Math.max(1e-4, s.vMax - s.vMin);
            double u = (v - s.vMin) / spanV;
            if (u <= s.deadzoneLowFrac || u >= s.deadzoneHighFrac) continue;

            double dLow = (u - s.deadzoneLowFrac) * s.activeSpanRad;
            double dHigh = (s.deadzoneHighFrac - u) * s.activeSpanRad;
            double dEdge = Math.min(dLow, dHigh);
            double r = Maths.clip(dEdge / Math.max(1e-3, fadeRad), 0.0, 1.0);
            double wEdge = 0.5 * (1.0 - Math.cos(Math.PI * r));
            if (wEdge <= 1e-6) continue;

            double sigma = Maths.clip(s.noiseStdRad, 0.002, 0.25);
            double wNoise = 1.0 / (sigma * sigma);
            double rawPhase = s.polarity * (u * s.activeSpanRad) - s.phaseOffsetRad;
            phases[i] = Maths.wrap(rawPhase);
            weights[i] = wEdge * wNoise;
            sigmas[i] = sigma;
            activeCandidates++;
        }

        int rejectedMask = 0;
        // Leave-one-out circular consensus outlier rejection when >= 3 channels are active
        if (activeCandidates >= 3) {
            for (int i = 0; i < TurretServoConfig.COUNT; i++) {
                if (weights[i] <= 0.0) continue;
                double sc = 0.0, ss = 0.0, sw = 0.0;
                int others = 0;
                for (int j = 0; j < TurretServoConfig.COUNT; j++) {
                    if (j == i || weights[j] <= 0.0) continue;
                    sc += weights[j] * Math.cos(phases[j]);
                    ss += weights[j] * Math.sin(phases[j]);
                    sw += weights[j];
                    others++;
                }
                if (others < 2 || sw <= 0.0) continue;
                double rLen = Math.hypot(sc, ss) / sw;
                if (rLen < 0.90) continue; // Other channels do not strongly agree; skip rejection.
                double ref = Math.atan2(ss, sc);
                double spread = 0.0;
                for (int j = 0; j < TurretServoConfig.COUNT; j++) {
                    if (j == i || weights[j] <= 0.0) continue;
                    spread = Math.max(spread, Math.abs(Maths.wrap(phases[j] - ref)));
                }
                if (spread <= CONSENSUS_TOLERANCE_RAD
                        && Math.abs(Maths.wrap(phases[i] - ref)) > OUTLIER_THRESHOLD_RAD) {
                    weights[i] = 0.0;
                    rejectedMask |= (1 << i);
                }
            }
        }

        double sumSin = 0.0, sumCos = 0.0, sumW = 0.0, sumNoiseVarNum = 0.0;
        int finalActive = 0;
        for (int i = 0; i < TurretServoConfig.COUNT; i++) {
            if (weights[i] <= 0.0) continue;
            sumSin += weights[i] * Math.sin(phases[i]);
            sumCos += weights[i] * Math.cos(phases[i]);
            sumW += weights[i];
            double wn = weights[i];
            sumNoiseVarNum += wn * wn * sigmas[i] * sigmas[i];
            finalActive++;
        }

        if (finalActive == 0 || sumW <= 1e-9 || (Math.abs(sumSin) < 1e-12 && Math.abs(sumCos) < 1e-12)) {
            return new FusionSample(Double.NaN, 0, rejectedMask, 0.02, phases, weights, false);
        }
        double fused = Math.atan2(sumSin, sumCos);
        double combinedNoise = Math.sqrt(sumNoiseVarNum) / sumW;
        return new FusionSample(fused, finalActive, rejectedMask, combinedNoise, phases, weights, true);
    }
}
