package org.firstinspires.ftc.teamcode.biobuzz.config;

import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/**
 * Shared JSON calibration & optimal controller schema for the 4xCR Servo Parallel Turret.
 * Read/written by Java calibration OpModes (01, 02, 05) and Python offline SysId/optimizer.
 */
public final class TurretServoConfig {
    public static final int COUNT = 4;

    public static final class SensorCalib {
        public String name;
        public double vMin = 0.08;
        public double vMax = 3.22;
        public double activeSpanRad = Math.toRadians(RobotConfig.TURRET_ANALOG_ACTIVE_SPAN_DEG);
        public double deadzoneLowFrac = 0.03;
        public double deadzoneHighFrac = 0.97;
        public int polarity = 1;
        public double phaseOffsetRad = 0.0;
        public double noiseStdRad = 0.008;
        public boolean enabled = true;

        public SensorCalib(String name) {
            this.name = name;
        }

        public SensorCalib copy() {
            SensorCalib c = new SensorCalib(name);
            c.vMin = vMin;
            c.vMax = vMax;
            c.activeSpanRad = activeSpanRad;
            c.deadzoneLowFrac = deadzoneLowFrac;
            c.deadzoneHighFrac = deadzoneHighFrac;
            c.polarity = polarity;
            c.phaseOffsetRad = phaseOffsetRad;
            c.noiseStdRad = noiseStdRad;
            c.enabled = enabled;
            return c;
        }

        public JSONObject toJson() throws JSONException {
            return new JSONObject()
                    .put("name", name)
                    .put("vMin", vMin)
                    .put("vMax", vMax)
                    .put("activeSpanRad", activeSpanRad)
                    .put("deadzoneLowFrac", deadzoneLowFrac)
                    .put("deadzoneHighFrac", deadzoneHighFrac)
                    .put("polarity", polarity)
                    .put("phaseOffsetRad", phaseOffsetRad)
                    .put("noiseStdRad", noiseStdRad)
                    .put("enabled", enabled);
        }

        public static SensorCalib fromJson(JSONObject o, String fallbackName) {
            SensorCalib c = new SensorCalib(o.optString("name", fallbackName));
            c.vMin = finiteOr(o.optDouble("vMin"), c.vMin);
            c.vMax = finiteOr(o.optDouble("vMax"), c.vMax);
            if (c.vMax <= c.vMin + 0.1) {
                c.vMin = 0.08;
                c.vMax = 3.22;
            }
            c.activeSpanRad = Maths.clip(finiteOr(o.optDouble("activeSpanRad"), c.activeSpanRad), Math.PI, Maths.TURN);
            c.deadzoneLowFrac = Maths.clip(finiteOr(o.optDouble("deadzoneLowFrac"), c.deadzoneLowFrac), 0.0, 0.20);
            c.deadzoneHighFrac = Maths.clip(finiteOr(o.optDouble("deadzoneHighFrac"), c.deadzoneHighFrac), 0.80, 1.0);
            c.polarity = o.optInt("polarity", 1) >= 0 ? 1 : -1;
            c.phaseOffsetRad = Maths.wrap(finiteOr(o.optDouble("phaseOffsetRad"), 0.0));
            c.noiseStdRad = Maths.clip(finiteOr(o.optDouble("noiseStdRad"), c.noiseStdRad), 0.001, 0.25);
            c.enabled = o.optBoolean("enabled", true);
            return c;
        }
    }

    public static final class ServoCalib {
        public String name;
        public int polarity = 1;
        public double neutralPos = 0.50;
        public double deadbandPos = 0.025;
        public double deadbandNeg = 0.025;
        public double gainScale = 1.0;
        public double backlashRad = 0.015;
        public boolean enabled = true;

        public ServoCalib(String name) {
            this.name = name;
        }

        public ServoCalib copy() {
            ServoCalib c = new ServoCalib(name);
            c.polarity = polarity;
            c.neutralPos = neutralPos;
            c.deadbandPos = deadbandPos;
            c.deadbandNeg = deadbandNeg;
            c.gainScale = gainScale;
            c.backlashRad = backlashRad;
            c.enabled = enabled;
            return c;
        }

        public JSONObject toJson() throws JSONException {
            return new JSONObject()
                    .put("name", name)
                    .put("polarity", polarity)
                    .put("neutralPos", neutralPos)
                    .put("deadbandPos", deadbandPos)
                    .put("deadbandNeg", deadbandNeg)
                    .put("gainScale", gainScale)
                    .put("backlashRad", backlashRad)
                    .put("enabled", enabled);
        }

        public static ServoCalib fromJson(JSONObject o, String fallbackName) {
            ServoCalib c = new ServoCalib(o.optString("name", fallbackName));
            c.polarity = o.optInt("polarity", 1) >= 0 ? 1 : -1;
            c.neutralPos = Maths.clip(finiteOr(o.optDouble("neutralPos"), 0.50), 0.40, 0.60);
            c.deadbandPos = Maths.clip(finiteOr(o.optDouble("deadbandPos"), 0.025), 0.0, 0.20);
            c.deadbandNeg = Maths.clip(finiteOr(o.optDouble("deadbandNeg"), 0.025), 0.0, 0.20);
            c.gainScale = Maths.clip(finiteOr(o.optDouble("gainScale"), 1.0), 0.50, 1.50);
            c.backlashRad = Maths.clip(finiteOr(o.optDouble("backlashRad"), 0.015), 0.0, 0.35);
            c.enabled = o.optBoolean("enabled", true);
            return c;
        }
    }

    public static final class PlantParams {
        public double kSPos = 0.06;
        public double kVPos = 0.14;
        public double kAPos = 0.025;
        public double kSNeg = 0.06;
        public double kVNeg = 0.14;
        public double kANeg = 0.025;
        public double delaySec = 0.035;
        public double baselineScale = 0.85;
        public boolean identified = false;
        public String source = "default";

        public PlantParams copy() {
            PlantParams p = new PlantParams();
            p.kSPos = kSPos;
            p.kVPos = kVPos;
            p.kAPos = kAPos;
            p.kSNeg = kSNeg;
            p.kVNeg = kVNeg;
            p.kANeg = kANeg;
            p.delaySec = delaySec;
            p.baselineScale = baselineScale;
            p.identified = identified;
            p.source = source;
            return p;
        }

        public JSONObject toJson() throws JSONException {
            return new JSONObject()
                    .put("kSPos", kSPos)
                    .put("kVPos", kVPos)
                    .put("kAPos", kAPos)
                    .put("kSNeg", kSNeg)
                    .put("kVNeg", kVNeg)
                    .put("kANeg", kANeg)
                    .put("delaySec", delaySec)
                    .put("baselineScale", baselineScale)
                    .put("identified", identified)
                    .put("source", source);
        }

        public static PlantParams fromJson(JSONObject o) {
            PlantParams p = new PlantParams();
            if (o == null) return p;
            p.kSPos = Maths.clip(finiteOr(o.optDouble("kSPos"), p.kSPos), 0.0, 0.6);
            p.kVPos = Maths.clip(finiteOr(o.optDouble("kVPos"), p.kVPos), 0.01, 2.0);
            p.kAPos = Maths.clip(finiteOr(o.optDouble("kAPos"), p.kAPos), 0.001, 1.0);
            p.kSNeg = Maths.clip(finiteOr(o.optDouble("kSNeg"), p.kSNeg), 0.0, 0.6);
            p.kVNeg = Maths.clip(finiteOr(o.optDouble("kVNeg"), p.kVNeg), 0.01, 2.0);
            p.kANeg = Maths.clip(finiteOr(o.optDouble("kANeg"), p.kANeg), 0.001, 1.0);
            p.delaySec = Maths.clip(finiteOr(o.optDouble("delaySec"), p.delaySec), 0.0, 0.25);
            p.baselineScale = Maths.clip(finiteOr(o.optDouble("baselineScale"), p.baselineScale), 0.3, 1.5);
            p.identified = o.optBoolean("identified", false);
            p.source = o.optString("source", "default");
            return p;
        }
    }

    public static final class ControllerParams {
        public double kP = 0.85;
        public double kI = 0.05;
        public double kD = 0.04;
        public double kFFS = 0.05;
        public double kFFV = 0.14;
        public double kFFA = 0.025;
        public double steadyErrorRad = Math.toRadians(3.0);
        public boolean calibrated = false;
        public String source = "default";
        public double[] dlqrGainK = new double[0];

        public ControllerParams copy() {
            ControllerParams c = new ControllerParams();
            c.kP = kP;
            c.kI = kI;
            c.kD = kD;
            c.kFFS = kFFS;
            c.kFFV = kFFV;
            c.kFFA = kFFA;
            c.steadyErrorRad = steadyErrorRad;
            c.calibrated = calibrated;
            c.source = source;
            c.dlqrGainK = dlqrGainK.clone();
            return c;
        }

        public JSONObject toJson() throws JSONException {
            JSONArray lqr = new JSONArray();
            for (double v : dlqrGainK) lqr.put(v);
            return new JSONObject()
                    .put("kP", kP)
                    .put("kI", kI)
                    .put("kD", kD)
                    .put("kFFS", kFFS)
                    .put("kFFV", kFFV)
                    .put("kFFA", kFFA)
                    .put("steadyErrorRad", steadyErrorRad)
                    .put("calibrated", calibrated)
                    .put("source", source)
                    .put("dlqrGainK", lqr);
        }

        public static ControllerParams fromJson(JSONObject o) {
            ControllerParams c = new ControllerParams();
            if (o == null) return c;
            c.kP = Maths.clip(finiteOr(o.optDouble("kP"), c.kP), 0.0, 12.0);
            c.kI = Maths.clip(finiteOr(o.optDouble("kI"), c.kI), 0.0, 6.0);
            c.kD = Maths.clip(finiteOr(o.optDouble("kD"), c.kD), 0.0, 2.0);
            c.kFFS = Maths.clip(finiteOr(o.optDouble("kFFS"), c.kFFS), 0.0, 0.6);
            c.kFFV = Maths.clip(finiteOr(o.optDouble("kFFV"), c.kFFV), 0.0, 2.0);
            c.kFFA = Maths.clip(finiteOr(o.optDouble("kFFA"), c.kFFA), 0.0, 1.0);
            c.steadyErrorRad = Maths.clip(finiteOr(o.optDouble("steadyErrorRad"), c.steadyErrorRad), 0.0, Math.toRadians(15));
            c.calibrated = o.optBoolean("calibrated", false);
            c.source = o.optString("source", "default");
            JSONArray lqr = o.optJSONArray("dlqrGainK");
            if (lqr != null && lqr.length() > 0 && lqr.length() <= 32) {
                double[] k = new double[lqr.length()];
                boolean ok = true;
                for (int i = 0; i < k.length; i++) {
                    k[i] = lqr.optDouble(i);
                    if (!Double.isFinite(k[i])) ok = false;
                }
                if (ok) c.dlqrGainK = k;
            }
            return c;
        }
    }

    public int version = 1;
    public boolean hardwareCalibrated = false;
    public double spanRad = Math.toRadians(352.0);
    public double forwardRad = Math.toRadians(176.0);
    public double sensorGearRatio = RobotConfig.TURRET_SENSOR_GEAR_RATIO;
    public double rightStopPhaseRad = 0.0;
    public final SensorCalib[] sensors = new SensorCalib[COUNT];
    public final ServoCalib[] servos = new ServoCalib[COUNT];
    public PlantParams plant = new PlantParams();
    public ControllerParams controller = new ControllerParams();

    private TurretServoConfig() {
        for (int i = 0; i < COUNT; i++) {
            sensors[i] = new SensorCalib(RobotConfig.TURRET_ANALOGS[i]);
            servos[i] = new ServoCalib(RobotConfig.TURRET_SERVOS[i]);
        }
    }

    public static TurretServoConfig defaults() {
        return new TurretServoConfig();
    }

    public TurretServoConfig copy() {
        TurretServoConfig c = new TurretServoConfig();
        c.version = version;
        c.hardwareCalibrated = hardwareCalibrated;
        c.spanRad = spanRad;
        c.forwardRad = forwardRad;
        c.sensorGearRatio = sensorGearRatio;
        c.rightStopPhaseRad = rightStopPhaseRad;
        for (int i = 0; i < COUNT; i++) {
            c.sensors[i] = sensors[i].copy();
            c.servos[i] = servos[i].copy();
        }
        c.plant = plant.copy();
        c.controller = controller.copy();
        return c;
    }

    public static TurretServoConfig load(CalibrationStore store) {
        if (store == null) return defaults();
        JSONObject doc = store.readJson(CalibrationStore.TURRET_SERVO_CALIB_FILE);
        return doc == null ? defaults() : fromJson(doc);
    }

    public boolean save(CalibrationStore store) {
        if (store == null) return false;
        try {
            return store.writeJson(CalibrationStore.TURRET_SERVO_CALIB_FILE, toJson());
        } catch (JSONException malformed) {
            RobotLog.ww("BioBuzzTurret", "Save %s failed: %s", CalibrationStore.TURRET_SERVO_CALIB_FILE, malformed);
            return false;
        }
    }

    public JSONObject toJson() throws JSONException {
        JSONArray sArr = new JSONArray();
        JSONArray mArr = new JSONArray();
        for (int i = 0; i < COUNT; i++) {
            sArr.put(sensors[i].toJson());
            mArr.put(servos[i].toJson());
        }
        return new JSONObject()
                .put("version", version)
                .put("kind", "biobuzz-turret-servo-calib")
                .put("hardwareCalibrated", hardwareCalibrated)
                .put("spanRad", spanRad)
                .put("forwardRad", forwardRad)
                .put("sensorGearRatio", sensorGearRatio)
                .put("rightStopPhaseRad", rightStopPhaseRad)
                .put("sensors", sArr)
                .put("servos", mArr)
                .put("plant", plant.toJson())
                .put("controller", controller.toJson());
    }

    public static TurretServoConfig fromJson(JSONObject doc) {
        TurretServoConfig cfg = defaults();
        if (doc == null) return cfg;
        cfg.version = doc.optInt("version", 1);
        cfg.hardwareCalibrated = doc.optBoolean("hardwareCalibrated", false);
        cfg.spanRad = Maths.clip(finiteOr(doc.optDouble("spanRad"), cfg.spanRad), Math.PI / 2, Maths.TURN);
        cfg.forwardRad = Maths.clip(finiteOr(doc.optDouble("forwardRad"), cfg.forwardRad), 0.0, cfg.spanRad);
        cfg.sensorGearRatio = Maths.clip(finiteOr(doc.optDouble("sensorGearRatio"), cfg.sensorGearRatio), 0.25, 20.0);
        cfg.rightStopPhaseRad = Maths.wrap(finiteOr(doc.optDouble("rightStopPhaseRad"), 0.0));
        JSONArray sArr = doc.optJSONArray("sensors");
        if (sArr != null) {
            for (int i = 0; i < Math.min(COUNT, sArr.length()); i++) {
                JSONObject item = sArr.optJSONObject(i);
                if (item != null) cfg.sensors[i] = SensorCalib.fromJson(item, RobotConfig.TURRET_ANALOGS[i]);
            }
        }
        JSONArray mArr = doc.optJSONArray("servos");
        if (mArr != null) {
            for (int i = 0; i < Math.min(COUNT, mArr.length()); i++) {
                JSONObject item = mArr.optJSONObject(i);
                if (item != null) cfg.servos[i] = ServoCalib.fromJson(item, RobotConfig.TURRET_SERVOS[i]);
            }
        }
        cfg.plant = PlantParams.fromJson(doc.optJSONObject("plant"));
        cfg.controller = ControllerParams.fromJson(doc.optJSONObject("controller"));
        return cfg;
    }

    public boolean geometryValid() {
        return Double.isFinite(spanRad) && spanRad >= Math.PI / 2 && spanRad <= Maths.TURN
                && Double.isFinite(forwardRad) && forwardRad >= 0.0 && forwardRad <= spanRad + Math.toRadians(10)
                && Double.isFinite(sensorGearRatio) && sensorGearRatio > 0.2;
    }

    public boolean sensorsValid() {
        int count = 0;
        for (SensorCalib s : sensors) {
            if (s != null && s.enabled && Math.abs(s.polarity) == 1 && s.vMax > s.vMin + 0.2) count++;
        }
        return count >= 2;
    }

    public boolean servosValid() {
        int count = 0;
        for (ServoCalib s : servos) {
            if (s != null && s.enabled && Math.abs(s.polarity) == 1) count++;
        }
        return count >= 1;
    }

    public double meanBacklashRad() {
        double sum = 0.0;
        int n = 0;
        for (ServoCalib s : servos) {
            if (s != null && s.enabled && Double.isFinite(s.backlashRad)) {
                sum += s.backlashRad;
                n++;
            }
        }
        return n > 0 ? sum / n : 0.015;
    }

    private static double finiteOr(double val, double fallback) {
        return Double.isFinite(val) ? val : fallback;
    }
}
