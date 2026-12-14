package org.firstinspires.ftc.teamcode.biobuzz.calibration;

import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.biobuzz.core.Maths;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Random;
import java.util.function.BooleanSupplier;

/**
 * Stabilized constrained Bayesian PID search (Constrained Expected Improvement)
 * with deduplicated Cholesky-safe Gaussian processes, physical-space safe recovery seed,
 * structured multi-axis warmup, and stationary-search / diverse-holdout verification.
 */
final class BayesianPidSearch {
    static final int MIN_ROUNDS = 10, MAX_ROUNDS = 16;
    static final int HISTORY_STRIDE = 6, HISTORY_ROWS = 40;
    static final int VERIFICATION_ROUNDS = 2;
    private static final int FINALISTS = 4, WARMUP_OBSERVATIONS = 6;
    private static final double MERGE_DISTANCE = 0.015;
    private static final double MIN_RADIUS = 0.10, MAX_RADIUS = 0.35;

    private final double[] min, max, scale, safeRecoveryCenter;
    private final Random random = new Random(27270);
    private final List<Observation> data = new ArrayList<>();
    private final List<Review> reviews = new ArrayList<>();
    private int historyCount;

    interface Trial {
        Result test(double[] gains, boolean verification, int pattern) throws InterruptedException;
    }

    static final class Result {
        final double cost, margin, steadyError;
        final boolean settled;
        final String reason;

        Result(double cost, double margin, boolean settled) {
            this(cost, margin, settled, "");
        }

        Result(double cost, double margin, boolean settled, String reason) {
            this(cost, margin, settled, reason, Double.NaN);
        }

        Result(double cost, double margin, boolean settled, String reason, double steadyError) {
            this.cost = cost;
            this.margin = margin;
            this.settled = settled;
            this.reason = reason;
            this.steadyError = steadyError;
        }

        static Result unavailable(String reason) {
            return new Result(Double.NaN, Double.NaN, false, reason);
        }
    }

    static final class Review {
        final double[] gains;
        final int passed;
        final double score, steadyError, measuredScore;
        final String firstFailure;

        Review(double[] gains, int passed, double score, String firstFailure, double steadyError, double measuredScore) {
            this.gains = gains;
            this.passed = passed;
            this.score = score;
            this.firstFailure = firstFailure;
            this.steadyError = steadyError;
            this.measuredScore = measuredScore;
        }

        boolean qualified() { return passed == VERIFICATION_ROUNDS && Double.isFinite(score); }
    }

    /**
     * @param safeRecoveryGains Physical (non-normalized) safe fallback gains (e.g. physics model seed).
     */
    BayesianPidSearch(double[] min, double[] max, double[] scale, double[] safeRecoveryGains) {
        this.min = min.clone();
        this.max = max.clone();
        this.scale = scale.clone();
        this.safeRecoveryCenter = normalize(safeRecoveryGains);
    }

    List<Review> reviews() { return new ArrayList<>(reviews); }
    Review incumbent() { return reviews.isEmpty() ? null : reviews.get(0); }

    Review bestCandidate() {
        return reviews.stream().skip(1).filter(Review::qualified)
                .min(Comparator.comparingDouble(row -> row.score)).orElse(null);
    }

    Review bestFallbackCandidate() {
        Review best = null;
        for (int i = 1; i < reviews.size(); i++) {
            Review row = reviews.get(i);
            if (!Double.isFinite(row.measuredScore) || row.measuredScore >= 8.5) continue;
            if (best == null || row.passed > best.passed
                    || (row.passed == best.passed && row.measuredScore < best.measuredScore)) {
                best = row;
            }
        }
        return best;
    }

    int searchCount() { return data.size() - historyCount; }
    int historyCount() { return historyCount; }

    double bestSearchCost() {
        return data.stream().skip(historyCount).mapToDouble(o -> o.result.cost).min().orElse(Double.NaN);
    }

    double bestQualifiedSearchCost() {
        return data.stream().skip(historyCount).filter(o -> o.result.settled && o.result.margin >= 0)
                .mapToDouble(o -> o.result.cost).min().orElse(Double.NaN);
    }

    void tune(double[] existing, Trial trial, BooleanSupplier cancelled, double[] history)
            throws InterruptedException {
        loadHistory(history);
        double[] baseline = normalize(existing);
        double[] center = baseline.clone();
        double radius = 0.28, best = Double.POSITIVE_INFINITY, record = Double.POSITIVE_INFINITY;
        double[] warmupCenter = baseline.clone();
        double warmupBestCost = Double.POSITIVE_INFINITY;

        int stagnant = 0, lastRecord = 0, gpRounds = 0;
        boolean resample = false;

        for (int round = 0, attempts = 0; round < MAX_ROUNDS && attempts < MAX_ROUNDS + 12
                && !cancelled.getAsBoolean(); attempts++) {
            boolean usedGp = !resample && round >= WARMUP_OBSERVATIONS;
            double[] x;
            if (resample) {
                x = sampleNovel(center, radius);
            } else if (round < WARMUP_OBSERVATIONS) {
                x = proposeWarmup(round, baseline, warmupCenter);
            } else {
                x = proposeCei(center, radius, best, cancelled);
            }
            if (cancelled.getAsBoolean()) return;
            double[] testedGains = gains(x);
            // Search phase uses stationary operating point (pattern = 0) so the GP fits a consistent function.
            Result score = trial.test(testedGains, false, 0);
            logInfo("PID search round %d (attempt %d, gp=%b): P=%.3f I=%.3f D=%.3f cost=%.3f margin=%+.3f settled=%b reason=%s",
                    round + 1, attempts + 1, usedGp, testedGains[0], testedGains[1], testedGains[2],
                    score == null ? Double.NaN : score.cost, score == null ? Double.NaN : score.margin,
                    score != null && score.settled, score == null ? "cancelled" : score.reason);
            resample = !measured(score);
            if (resample) continue;

            data.add(new Observation(x, score));
            round++;
            if (usedGp) gpRounds++;

            // Keep warmup perturbations anchored around the safer/better of baseline vs safeRecoveryCenter.
            if (round <= 2 && score.settled && score.margin >= 0 && score.cost < warmupBestCost) {
                warmupBestCost = score.cost;
                warmupCenter = x.clone();
            }

            if (score.settled && score.margin >= 0 && score.cost < record) {
                record = score.cost;
                lastRecord = round;
            }
            if (score.settled && score.margin >= 0 && score.cost < best - 0.01) {
                best = score.cost;
                center = x.clone();
                stagnant = 0;
                radius = Math.min(MAX_RADIUS, radius * 1.15);
            } else if (!Double.isFinite(best) && score.margin > -0.10) {
                // Before any feasible point exists, move trust center toward highest-margin point.
                double currentBestMargin = currentBestMargin();
                if (score.margin >= currentBestMargin - 1e-6) center = x.clone();
            } else if (usedGp && ++stagnant >= 3) {
                radius = Math.max(MIN_RADIUS, radius * 0.82);
                stagnant = 0;
            }
            if (round >= MIN_ROUNDS && gpRounds >= 4 && Double.isFinite(record)
                    && round - lastRecord >= 4) {
                break;
            }
        }
        if (cancelled.getAsBoolean() || searchCount() < MIN_ROUNDS) return;

        List<double[]> finalists = new ArrayList<>();
        finalists.add(baseline);
        List<Observation> rankedCurrent = new ArrayList<>(data.subList(historyCount, data.size()));
        rankedCurrent.sort(Comparator.comparingDouble(o -> o.result.cost));
        for (Observation o : rankedCurrent) {
            if (!o.result.settled || o.result.margin < 0) continue;
            if (isDistinct(finalists, o.x)) finalists.add(o.x);
            if (finalists.size() == FINALISTS) break;
        }
        if (finalists.size() < FINALISTS && historyCount > 0) {
            List<Observation> rankedHistory = new ArrayList<>(data.subList(0, historyCount));
            rankedHistory.sort(Comparator.comparingDouble(o -> o.result.cost));
            for (Observation o : rankedHistory) {
                if (!o.result.settled || o.result.margin < 0) continue;
                if (isDistinct(finalists, o.x)) finalists.add(o.x);
                if (finalists.size() == FINALISTS) break;
            }
        }
        if (finalists.size() < FINALISTS && data.size() >= WARMUP_OBSERVATIONS) {
            double[] gpOptimum = proposeFinalist(finalists, cancelled);
            if (gpOptimum != null && isDistinct(finalists, gpOptimum)) finalists.add(gpOptimum);
        }
        if (finalists.size() == 1 && !rankedCurrent.isEmpty()) {
            Observation safest = null;
            for (Observation o : rankedCurrent) {
                if (!isDistinct(finalists, o.x)) continue;
                if (safest == null || o.result.margin > safest.result.margin + 1e-6
                        || (Math.abs(o.result.margin - safest.result.margin) <= 1e-6
                        && o.result.cost < safest.result.cost)) {
                    safest = o;
                }
            }
            if (safest != null) finalists.add(safest.x);
        }

        double[][] costs = new double[finalists.size()][VERIFICATION_ROUNDS];
        double[] steadyErrors = new double[finalists.size()];
        Arrays.fill(steadyErrors, Double.NaN);
        double[] measuredSum = new double[finalists.size()];
        int[] measuredCount = new int[finalists.size()];
        int[] passed = new int[finalists.size()];
        String[] firstFailure = new String[finalists.size()];
        for (int repeat = 0; repeat < VERIFICATION_ROUNDS; repeat++) {
            for (int i = 0; i < finalists.size(); i++) {
                if (cancelled.getAsBoolean()) return;
                int j = (i + repeat) % finalists.size();
                double[] candidate = j == 0 ? existing.clone() : gains(finalists.get(j));
                Result result = trial.test(candidate, true, repeat);
                if (!measured(result) && !cancelled.getAsBoolean()) {
                    Result retry = trial.test(candidate, true, repeat);
                    if (retry != null) result = retry;
                }
                if (measured(result)) {
                    measuredSum[j] += result.cost;
                    measuredCount[j]++;
                    if (Double.isFinite(result.steadyError)) {
                        steadyErrors[j] = Double.isFinite(steadyErrors[j])
                                ? Math.max(steadyErrors[j], result.steadyError) : result.steadyError;
                    }
                }
                boolean pass = measured(result) && result.settled && result.margin >= 0;
                costs[j][repeat] = pass ? result.cost : Double.POSITIVE_INFINITY;
                if (pass) {
                    passed[j]++;
                } else if (firstFailure[j] == null) {
                    String reason = result != null && !result.reason.isEmpty() ? result.reason
                            : !measured(result) ? "无有效读数"
                            : result.margin < 0 ? "超调或收敛裕量不足" : "未停稳";
                    firstFailure[j] = "第 " + (repeat + 1) + " 组 " + reason;
                }
                logInfo("PID verify finalist %d round %d: P=%.3f I=%.3f D=%.3f pass=%b cost=%.3f margin=%+.3f steady=%.4f reason=%s",
                        j, repeat + 1, candidate[0], candidate[1], candidate[2], pass,
                        result == null ? Double.NaN : result.cost,
                        result == null ? Double.NaN : result.margin,
                        result == null ? Double.NaN : result.steadyError,
                        firstFailure[j] != null ? firstFailure[j] : "ok");
            }
        }
        for (int i = 0; i < costs.length; i++) {
            double value = passed[i] == VERIFICATION_ROUNDS ? validationScore(costs[i]) : Double.POSITIVE_INFINITY;
            double measuredScore = measuredCount[i] > 0 ? measuredSum[i] / measuredCount[i] : Double.POSITIVE_INFINITY;
            reviews.add(new Review(i == 0 ? existing.clone() : gains(finalists.get(i)), passed[i], value,
                    firstFailure[i], steadyErrors[i], measuredScore));
        }
    }

    private double currentBestMargin() {
        double m = Double.NEGATIVE_INFINITY;
        for (int i = historyCount; i < data.size(); i++) {
            m = Math.max(m, data.get(i).result.margin);
        }
        return m;
    }

    private double[] proposeWarmup(int round, double[] baseline, double[] anchor) {
        if (round == 0) return baseline.clone();
        if (round == 1 && distance(safeRecoveryCenter, baseline) >= 0.04) {
            return safeRecoveryCenter.clone();
        }
        double[] x = anchor.clone();
        int step = round - 1;
        if (step == 1) x[0] = Maths.clip(x[0] + 0.16, 0, 1);
        else if (step == 2) {
            x[0] = Maths.clip(x[0] - 0.14, 0, 1);
            x[2] = Maths.clip(x[2] + 0.16, 0, 1);
        } else if (step == 3) x[1] = Maths.clip(x[1] + 0.16, 0, 1);
        else x[2] = Maths.clip(x[2] + 0.18, 0, 1);

        if (distance(x, anchor) > 0.03 && nearestDistance(x) >= 0.025) return x;
        return sampleNovel(anchor, 0.24);
    }

    private void loadHistory(double[] history) {
        if (history == null) return;
        for (int i = 0; i + HISTORY_STRIDE <= history.length; i += HISTORY_STRIDE) {
            double[] old = {history[i], history[i + 1], history[i + 2]};
            boolean inBounds = true;
            for (int axis = 0; axis < 3; axis++) {
                inBounds &= Double.isFinite(old[axis]) && old[axis] >= min[axis] && old[axis] <= max[axis];
            }
            Result remembered = new Result(history[i + 3], history[i + 4], history[i + 5] >= 0.5);
            if (inBounds && measured(remembered)) data.add(new Observation(normalize(old), remembered));
        }
        historyCount = data.size();
    }

    double[] history() {
        int rows = Math.min(HISTORY_ROWS, data.size());
        double[] result = new double[rows * HISTORY_STRIDE];
        for (int i = 0; i < rows; i++) {
            Observation row = data.get(data.size() - rows + i);
            int j = i * HISTORY_STRIDE;
            System.arraycopy(gains(row.x), 0, result, j, 3);
            result[j + 3] = row.result.cost;
            result[j + 4] = row.result.margin;
            result[j + 5] = row.result.settled ? 1 : 0;
        }
        return result;
    }

    private static boolean measured(Result result) {
        return result != null && Maths.finite(result.cost, result.margin);
    }

    /** Deduplicates near-identical observations so the GP Gram matrix never turns singular. */
    private static List<Observation> deduplicate(List<Observation> raw) {
        List<Observation> merged = new ArrayList<>();
        List<Integer> counts = new ArrayList<>();
        for (Observation obs : raw) {
            int match = -1;
            for (int i = 0; i < merged.size(); i++) {
                if (distance(obs.x, merged.get(i).x) < MERGE_DISTANCE) {
                    match = i;
                    break;
                }
            }
            if (match < 0) {
                merged.add(obs);
                counts.add(1);
            } else {
                int c = counts.get(match);
                Observation prev = merged.get(match);
                double w = 1.0 / (c + 1);
                double avgCost = prev.result.cost * (1 - w) + obs.result.cost * w;
                double avgMargin = prev.result.margin * (1 - w) + obs.result.margin * w;
                double[] avgX = {
                        prev.x[0] * (1 - w) + obs.x[0] * w,
                        prev.x[1] * (1 - w) + obs.x[1] * w,
                        prev.x[2] * (1 - w) + obs.x[2] * w
                };
                merged.set(match, new Observation(avgX,
                        new Result(avgCost, avgMargin, prev.result.settled && obs.result.settled)));
                counts.set(match, c + 1);
            }
        }
        return merged;
    }

    private double[] proposeCei(double[] center, double radius, double fBest, BooleanSupplier cancelled) {
        List<Observation> clean = deduplicate(data);
        GaussianProcess objective = GaussianProcess.fit(clean, false);
        GaussianProcess safety = GaussianProcess.fit(clean, true);
        boolean hasFeasible = Double.isFinite(fBest);

        double[] winner = null;
        double bestScore = Double.NEGATIVE_INFINITY;
        double[] fallback = null;
        double bestFallback = Double.NEGATIVE_INFINITY;
        double[] work = new double[clean.size()];

        for (int i = 0; i < 4096; i++) {
            if (i % 64 == 0 && cancelled.getAsBoolean()) break;
            double[] x = i < 2048
                    ? sample(center, Math.max(MIN_RADIUS, radius))
                    : new double[]{random.nextDouble(), random.nextDouble(), random.nextDouble()};

            double nearest = Double.POSITIVE_INFINITY;
            boolean nearSevereViolation = false;
            for (Observation o : data) {
                double separation = distance(x, o.x);
                nearest = Math.min(nearest, separation);
                if (o.result.margin < -0.15 && separation < 0.06) {
                    nearSevereViolation = true;
                }
            }
            if (nearest < 0.020) continue;

            double[] limit = safety.predict(x, work);
            double[] cost = objective.predict(x, work);
            if (!Double.isFinite(limit[0]) || !Double.isFinite(limit[1])
                    || !Double.isFinite(cost[0]) || !Double.isFinite(cost[1])) continue;

            double pFeas = normCdf(limit[0] / Math.max(1e-4, limit[1]));
            double fb = pFeas - 0.05 * cost[0];
            if (fb > bestFallback) {
                bestFallback = fb;
                fallback = x;
            }
            if (nearSevereViolation) continue;

            double score;
            if (!hasFeasible) {
                score = pFeas * (1.0 + 0.1 * cost[1]);
            } else {
                double sigma = Math.max(1e-4, cost[1]);
                double imp = fBest - cost[0];
                double z = imp / sigma;
                double ei = imp * normCdf(z) + sigma * normPdf(z);
                score = ei * pFeas;
            }
            if (score > bestScore) {
                bestScore = score;
                winner = x;
            }
        }
        if (winner != null) return winner;
        return fallback != null ? fallback : sampleNovel(safeRecoveryCenter, 0.25);
    }

    private double[] proposeFinalist(List<double[]> finalists, BooleanSupplier cancelled) {
        List<Observation> clean = deduplicate(data);
        GaussianProcess objective = GaussianProcess.fit(clean, false);
        GaussianProcess safety = GaussianProcess.fit(clean, true);
        double[] winner = null;
        double bestCost = Double.POSITIVE_INFINITY;
        double[] work = new double[clean.size()];
        for (int i = 0; i < 2048; i++) {
            if (i % 64 == 0 && cancelled.getAsBoolean()) break;
            double[] x = {random.nextDouble(), random.nextDouble(), random.nextDouble()};
            if (!isDistinct(finalists, x)) continue;
            double[] limit = safety.predict(x, work);
            if (!Double.isFinite(limit[0]) || limit[0] < 0.02) continue;
            double[] cost = objective.predict(x, work);
            if (Double.isFinite(cost[0]) && cost[0] < bestCost) {
                bestCost = cost[0];
                winner = x;
            }
        }
        return winner;
    }

    private double[] sampleNovel(double[] center, double radius) {
        double[] best = sample(center, radius);
        double bestNearest = nearestDistance(best);
        if (bestNearest >= 0.04) return best;
        for (int attempt = 1; attempt < 32; attempt++) {
            double[] candidate = sample(center, radius);
            double nearest = nearestDistance(candidate);
            if (nearest >= 0.04) return candidate;
            if (nearest > bestNearest) {
                bestNearest = nearest;
                best = candidate;
            }
        }
        return best;
    }

    private double nearestDistance(double[] x) {
        double nearest = Double.POSITIVE_INFINITY;
        for (Observation o : data) nearest = Math.min(nearest, distance(x, o.x));
        return nearest;
    }

    private static boolean isDistinct(List<double[]> existing, double[] candidate) {
        return existing.stream().noneMatch(x -> distance(x, candidate) <= 0.035);
    }

    private double[] sample(double[] center, double radius) {
        double[] x = new double[3];
        for (int i = 0; i < x.length; i++) {
            double lo = Math.max(0, center[i] - radius), hi = Math.min(1, center[i] + radius);
            x[i] = lo + random.nextDouble() * (hi - lo);
        }
        return x;
    }

    private static double validationScore(double[] scores) {
        return 0.65 * Maths.median(scores, scores.length)
                + 0.35 * Arrays.stream(scores).max().orElse(Double.POSITIVE_INFINITY);
    }

    private double[] normalize(double[] gains) {
        double[] x = new double[3];
        for (int i = 0; i < x.length; i++) {
            double denom = Math.max(1e-6, scale[i]);
            x[i] = Maths.clip(
                    Math.log1p((Maths.clip(gains[i], min[i], max[i]) - min[i]) / denom)
                            / Math.log1p(Math.max(1e-6, max[i] - min[i]) / denom),
                    0.0, 1.0);
        }
        return x;
    }

    private double[] gains(double[] x) {
        double[] gains = new double[3];
        for (int i = 0; i < x.length; i++) {
            double denom = Math.max(1e-6, scale[i]);
            gains[i] = min[i] + denom * Math.expm1(x[i] * Math.log1p(Math.max(1e-6, max[i] - min[i]) / denom));
        }
        return gains;
    }

    private static double normPdf(double z) {
        return Math.exp(-0.5 * z * z) / Math.sqrt(2.0 * Math.PI);
    }

    private static double normCdf(double z) {
        double sign = z < 0 ? -1.0 : 1.0;
        double x = Math.abs(z) / Math.sqrt(2.0);
        double t = 1.0 / (1.0 + 0.3275911 * x);
        double y = 1.0 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t
                + 0.254829592) * t * Math.exp(-x * x);
        return 0.5 * (1.0 + sign * y);
    }

    private static double distance(double[] a, double[] b) {
        return Math.sqrt(square(a[0] - b[0]) + square(a[1] - b[1]) + square(a[2] - b[2]));
    }

    private static double square(double value) { return value * value; }

    private static void logInfo(String fmt, Object... args) {
        try {
            RobotLog.ii("BioBuzzCalibration", fmt, args);
        } catch (Throwable ignored) {
            // Allows pure-Java desktop unit tests without Android RobotLog runtime.
        }
    }

    private static final class Observation {
        final double[] x;
        final Result result;

        Observation(double[] x, Result result) {
            this.x = x;
            this.result = result;
        }
    }

    private static final class GaussianProcess {
        final List<Observation> data;
        final double mean, deviation, length, noise, loss;
        final double[][] lower;
        final double[] alpha;
        final boolean valid;

        static GaussianProcess fit(List<Observation> data, boolean constraint) {
            if (data.isEmpty()) return new GaussianProcess(data, 0.0, 1.0);
            double[] y = data.stream().mapToDouble(o -> constraint ? o.result.margin : o.result.cost).toArray();
            double mean = Arrays.stream(y).average().orElse(0);
            double deviation = Math.max(constraint ? 0.12 : 0.10,
                    Math.sqrt(Arrays.stream(y).map(v -> square(v - mean)).average().orElse(0)));
            for (int i = 0; i < y.length; i++) y[i] = (y[i] - mean) / deviation;

            GaussianProcess best = null;
            for (double length : new double[]{0.14, 0.24, 0.38, 0.60}) {
                for (double noise : new double[]{0.05, 0.12, 0.25}) {
                    GaussianProcess model = new GaussianProcess(data, y, mean, deviation, length, noise);
                    if (model.valid && Double.isFinite(model.loss) && (best == null || model.loss < best.loss)) {
                        best = model;
                    }
                }
            }
            if (best == null) {
                for (double jitter : new double[]{0.4, 0.8}) {
                    GaussianProcess model = new GaussianProcess(data, y, mean, deviation, 0.35, jitter);
                    if (model.valid && Double.isFinite(model.loss)) return model;
                }
                return new GaussianProcess(data, mean, deviation);
            }
            return best;
        }

        private GaussianProcess(List<Observation> data, double mean, double deviation) {
            this.data = data;
            this.mean = mean;
            this.deviation = deviation;
            this.length = 0.35;
            this.noise = 1.0;
            this.lower = new double[0][0];
            this.alpha = new double[0];
            this.loss = Double.POSITIVE_INFINITY;
            this.valid = false;
        }

        GaussianProcess(List<Observation> data, double[] y, double mean, double deviation, double length,
                        double noise) {
            this.data = data;
            this.mean = mean;
            this.deviation = deviation;
            this.length = length;
            this.noise = noise;
            int n = data.size();
            lower = new double[n][n];
            double likelihood = 0;
            boolean ok = true;
            for (int i = 0; i < n; i++) {
                for (int j = 0; j <= i; j++) {
                    double value = i == j ? 1 + noise : kernel(data.get(i).x, data.get(j).x);
                    for (int k = 0; k < j; k++) value -= lower[i][k] * lower[j][k];
                    if (i == j) {
                        if (!Double.isFinite(value) || value <= 1e-10) {
                            ok = false;
                            break;
                        }
                        lower[i][j] = Math.sqrt(value);
                    } else {
                        lower[i][j] = value / lower[j][j];
                    }
                }
                if (!ok) break;
                likelihood += Math.log(lower[i][i]);
            }
            if (!ok) {
                this.alpha = new double[0];
                this.loss = Double.POSITIVE_INFINITY;
                this.valid = false;
                return;
            }
            alpha = y.clone();
            forward(alpha);
            for (double value : alpha) likelihood += 0.5 * value * value;
            loss = likelihood;
            for (int i = n - 1; i >= 0; i--) {
                for (int j = i + 1; j < n; j++) alpha[i] -= lower[j][i] * alpha[j];
                alpha[i] /= lower[i][i];
            }
            valid = Maths.finite(alpha) && Double.isFinite(loss);
        }

        double[] predict(double[] x, double[] work) {
            if (!valid || data.isEmpty()) {
                return new double[]{mean, deviation};
            }
            double value = 0;
            for (int i = 0; i < data.size(); i++) {
                work[i] = kernel(x, data.get(i).x);
                value += alpha[i] * work[i];
            }
            forward(work);
            double variance = 1 + noise * 0.25;
            for (int i = 0; i < data.size(); i++) variance -= square(work[i]);
            double predMean = mean + deviation * value;
            double predStd = deviation * Math.sqrt(Math.max(1e-8, variance));
            return new double[]{
                    Double.isFinite(predMean) ? predMean : mean,
                    Double.isFinite(predStd) ? predStd : deviation
            };
        }

        private void forward(double[] values) {
            for (int i = 0; i < data.size(); i++) {
                for (int j = 0; j < i; j++) values[i] -= lower[i][j] * values[j];
                values[i] /= lower[i][i];
            }
        }

        private double kernel(double[] a, double[] b) {
            double d = Math.sqrt(5) * distance(a, b) / length;
            return (1 + d + d * d / 3) * Math.exp(-d);
        }
    }
}
