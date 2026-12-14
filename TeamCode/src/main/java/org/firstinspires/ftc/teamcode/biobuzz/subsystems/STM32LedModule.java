/*   MIT License
 *   Copyright (c) 2024-2025
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.hardware.I2cAddr;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.hardware.I2cWaitControl;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.annotations.I2cDeviceType;
import com.qualcomm.robotcore.util.RobotLog;

import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.Locale;
import java.util.Map;
import java.util.function.LongSupplier;

/**
 * <h1>STM32 Smart LED & Buzzer Module Driver (V3 Firmware)</h1>
 * <p>Use on the OpMode thread. All setters, including assignId and turnOff, queue requests.
 * Call {@link #update()} once at the end of every init and active loop, even if nothing
 * changed. The Hub may still block inside a single SDK call.</p>
 * <p>Assign IDs during init. Trigger beeps and progress on edges. Only persistent effects
 * are refreshed when idle. Request off while the loop is still running so it has a slot.</p>
 */
@I2cDeviceType
@DeviceProperties(
        name = "STM32 Smart LED Module V3",
        xmlTag = "STM32LedModule",
        description = "Advanced I2C LED & Buzzer Driver (V3 Engine)"
)
public class STM32LedModule extends I2cDeviceSynchDevice<I2cDeviceSynch> {

    public static final I2cAddr DEFAULT_ADDRESS = I2cAddr.create7bit(0x60);
    private static final String TAG = "STM32_LED";
    private static final int MAX_WRITE_BYTES = 100; // Lynx limit, including '&'
    private static final int MAX_STATES = 128;
    private static final int MAX_EVENTS = 4;
    private static final long WRITE_INTERVAL_NS = 100_000_000L;
    private static final long EVENT_LIFETIME_NS = 500_000_000L;
    private static final long SLOW_WRITE_NS = 50_000_000L;
    private static final long BACKOFF_NS = 1_000_000_000L;
    private static final long CACHE_LIFETIME_NS = 5_000_000_000L;
    private static final long REFRESH_GAP_NS = 1_000_000_000L;

    private static final class State {
        final String key; // Module ID or "A ENAT L1" for an individual pixel.
        String desired, submitted;
        long refreshAt;
        State(String key) { this.key = key; }
    }

    private static final class Event {
        final String command;
        final boolean progress;
        final long expiresAt;
        Event(String command, boolean progress, long expiresAt) {
            this.command = command;
            this.progress = progress;
            this.expiresAt = expiresAt;
        }
    }

    private final Map<String, State> states = new LinkedHashMap<>();
    private final ArrayDeque<Event> events = new ArrayDeque<>();
    private final LinkedHashSet<Character> assignments = new LinkedHashSet<>();
    private final Map<Character, Long> assignedAt = new LinkedHashMap<>();
    private final LongSupplier clock;
    private long nextWrite, retryAfter, nextWarning, nextRefresh;
    private boolean lastWasEvent;
    private char pendingDefault;

    // Default ID for single-module setups
    public char defaultId = 'A';

    // ==========================================
    // Public Enums & Constants
    // ==========================================

    /** Standard Hex Colors for Convenience */
    public static class Color {
        public static final int RED     = 0xFF0000;
        public static final int GREEN   = 0x00FF00;
        public static final int BLUE    = 0x0000FF;
        public static final int WHITE   = 0xFFFFFF;
        public static final int BLACK   = 0x000000; // OFF
        public static final int YELLOW  = 0xFFFF00;
        public static final int CYAN    = 0x00FFFF;
        public static final int MAGENTA = 0xFF00FF;
        public static final int ORANGE  = 0xFFA500;
        public static final int PURPLE  = 0x800080;
        public static final int GOLD    = 0xFFD700;
        public static final int PINK    = 0xFFC0CB;
    }

    /** Flow Direction for Animations */
    public enum Direction {
        RIGHT("R"), LEFT("L");
        public final String code;
        Direction(String code) { this.code = code; }
    }

    /** Erase/Fade behavior for Progress Bar */
    public enum FadeType {
        GLOBAL_FADE("F"),          // Whole bar fades out at once
        DIRECTIONAL_ERASE("FB"),   // Erases in the same direction it filled
        NONE("");                  // Does not fade automatically
        public final String code;
        FadeType(String code) { this.code = code; }
    }

    // ==========================================
    // Initialization
    // ==========================================

    public STM32LedModule(I2cDeviceSynch deviceClient, boolean deviceClientIsOwned) {
        this(deviceClient, deviceClientIsOwned, System::nanoTime);
    }

    STM32LedModule(I2cDeviceSynch deviceClient, boolean deviceClientIsOwned, LongSupplier clock) {
        super(deviceClient, deviceClientIsOwned);
        this.clock = clock;
        resetWrites();
        this.deviceClient.setI2cAddress(DEFAULT_ADDRESS);
        super.registerArmingStateCallback(false);
        this.deviceClient.engage();
    }

    @Override public Manufacturer getManufacturer() { return Manufacturer.Other; }
    @Override public String getDeviceName() { return "STM32 Smart LED Module V3"; }
    @Override protected synchronized boolean doInitialize() {
        resetWrites();
        return true; // The LED protocol has no documented presence probe.
    }

    @Override public void resetDeviceConfigurationForOpMode() {
        resetWrites();
        super.resetDeviceConfigurationForOpMode();
    }

    // ==========================================
    // Internal Core Methods
    // ==========================================

    private void resetWrites() {
        states.clear();
        events.clear();
        assignments.clear();
        assignedAt.clear();
        pendingDefault = 0;
        lastWasEvent = false;
        nextWrite = retryAfter = nextWarning = nextRefresh = clock.getAsLong();
    }

    private void warn(String message) {
        long now = clock.getAsLong();
        if (now - nextWarning >= 0) {
            nextWarning = now + BACKOFF_NS;
            RobotLog.ww(TAG, message);
        }
    }

    private boolean validCommand(char id, String command) {
        // All remaining characters come from ASCII literals and Locale.US numbers.
        if (id < '!' || id > '~' || id == '&') {
            warn("Invalid KIRIN module ID");
            return false;
        }
        if (command.length() + 1 > MAX_WRITE_BYTES) {
            warn("KIRIN command exceeds 100 bytes: " + (command.length() + 1));
            return false;
        }
        return true;
    }

    private void expireEvents(long now) {
        while (!events.isEmpty() && now - events.peekFirst().expiresAt >= 0) {
            events.removeFirst();
        }
    }

    // Beeps and progress increments are edges, not states. Never retry an ambiguous write.
    private void queueEvent(char id, String command, boolean progress) {
        if (!validCommand(id, command)) return;
        long now = clock.getAsLong();
        if (now - retryAfter < 0 || Thread.currentThread().isInterrupted()) return;
        expireEvents(now);
        if (events.size() >= MAX_EVENTS) {
            warn("KIRIN event queue full, skipping trigger");
            return;
        }
        if (progress) {
            states.remove(String.valueOf(id));
            removePixels(id);
        }
        events.addLast(new Event(command, progress, now + EVENT_LIFETIME_NS));
    }

    private void removePixels(char id) {
        Iterator<String> keys = states.keySet().iterator();
        while (keys.hasNext()) {
            String key = keys.next();
            if (key.length() > 1 && key.charAt(0) == id) keys.remove();
        }
    }

    private void setEffect(char id, String command) {
        if (!validCommand(id, command)) return;
        removePixels(id);
        // A newer whole-strip request supersedes queued progress for this module.
        Iterator<Event> it = events.iterator();
        while (it.hasNext()) {
            Event event = it.next();
            if (event.progress && event.command.charAt(0) == id) it.remove();
        }
        queueState(String.valueOf(id), command);
    }

    // Evict a cached pixel before an unsent one. An OFF or whole-strip request
    // must still fit when every slot is occupied by pending pixel changes.
    private boolean makeRoom(boolean wholeStrip) {
        if (states.size() < MAX_STATES) return true;
        String victim = null;
        for (State state : states.values()) {
            if (state.key.length() == 1) continue;
            if (state.desired.equals(state.submitted)) {
                victim = state.key;
                break;
            }
            if (wholeStrip && victim == null) victim = state.key;
        }
        if (victim == null) return false;
        states.remove(victim);
        return true;
    }

    private void queueState(String key, String command) {
        State state = states.get(key);
        if (state == null) {
            if (!makeRoom(key.length() == 1)) {
                warn("KIRIN pixel state limit reached");
                return;
            }
            state = new State(key);
            states.put(key, state);
        }
        state.desired = command;
    }

    private void invalidate(char id) {
        for (State state : states.values()) {
            if (id == 0 || state.key.charAt(0) == id) state.submitted = null;
        }
    }

    private void backOff() {
        retryAfter = clock.getAsLong() + BACKOFF_NS;
        invalidate((char) 0);
        events.clear();
        assignedAt.clear();
    }

    /**
     * Call once at the end of every init/TeleOp loop, after all requests for this frame.
     * Only this method starts I2C writes. A call issues at most one SDK write, and all
     * command types share a minimum 100 ms gap measured from the previous return.
     */
    public void update() {
        long now = clock.getAsLong();
        if (now - nextWrite < 0 || now - retryAfter < 0 || Thread.currentThread().isInterrupted()) return;
        expireEvents(now);
        if (assignments.isEmpty() && states.isEmpty() && events.isEmpty()) return;

        try {
            if (!deviceClient.isArmed()) {
                backOff();
                return;
            }
            if (!assignments.isEmpty()) {
                char id = assignments.iterator().next();
                if (write("ASSIGN " + id)) {
                    assignments.remove(id);
                    assignedAt.put(id, clock.getAsLong());
                    if (pendingDefault == id) {
                        defaultId = id;
                        pendingDefault = 0;
                    }
                    invalidate(id);
                }
                return;
            }

            State dirty = null;
            State refresh = null;
            for (State state : states.values()) {
                if (!state.desired.equals(state.submitted)) {
                    if (state.desired.endsWith(" ENF")) {
                        submitState(state);
                        return;
                    }
                    if (dirty == null) dirty = state;
                } else if (refresh == null && now - state.refreshAt >= 0 && now - nextRefresh >= 0) {
                    refresh = state;
                }
            }
            // Alternate with events, even when a refresh is the only outstanding state.
            if (!events.isEmpty() && (!lastWasEvent || (dirty == null && refresh == null))) {
                lastWasEvent = true;
                write(events.removeFirst().command);
            } else if (dirty != null) {
                submitState(dirty);
            } else if (refresh != null) {
                submitState(refresh);
                nextRefresh = clock.getAsLong() + REFRESH_GAP_NS;
            }
        } catch (OpModeManagerImpl.ForceStopException stop) {
            throw stop;
        } catch (RuntimeException failure) {
            backOff();
            RobotLog.ee(TAG, failure, "KIRIN write failed, pausing LED traffic");
        }
    }

    // ATOMIC still waits for the Hub. A quick return is not an LED acknowledgement.
    private boolean write(String command) {
        byte[] payload = (command + "&").getBytes(StandardCharsets.US_ASCII);
        long start = clock.getAsLong();
        deviceClient.write(payload, I2cWaitControl.ATOMIC);
        long end = clock.getAsLong();
        nextWrite = end + WRITE_INTERVAL_NS;
        if (Thread.currentThread().isInterrupted() || end - start >= SLOW_WRITE_NS) {
            backOff();
            if (!Thread.currentThread().isInterrupted()) {
                warn("Slow KIRIN write (" + (end - start) / 1_000_000L + " ms), pausing LED traffic");
            }
            return false;
        }
        return true;
    }

    private void submitState(State state) {
        lastWasEvent = false;
        if (!write(state.desired)) return;
        state.submitted = state.desired;
        state.refreshAt = clock.getAsLong() + CACHE_LIFETIME_NS;
        // A pixel override must never be erased by a later refresh of the base effect.
        if (state.key.length() > 1) states.remove(state.key.substring(0, 1));
        states.remove(state.key);
        states.put(state.key, state); // Rotate fairly across IDs and pixels.
    }

    private char targetId() {
        return pendingDefault == 0 ? defaultId : pendingDefault;
    }

    private static String colorToHex(int color) {
        return Integer.toHexString(0x1000000 | (color & 0xFFFFFF)).substring(1).toUpperCase(Locale.ROOT);
    }

    private int clamp(int val, int min, int max) {
        return Math.max(min, Math.min(max, val));
    }

    // ==========================================
    // Basic API (V1 / V2 Compatible)
    // ==========================================

    /**
     * Queue assignments in order. Requests without an explicit ID immediately target the
     * selected module. The public default follows a timely SDK return, not a device ACK.
     */
    public void assignId(char id) {
        if (!validCommand(id, "ASSIGN " + id)) return;
        Long sent = assignedAt.get(id);
        if (sent != null && clock.getAsLong() - sent < BACKOFF_NS) {
            pendingDefault = 0;
            defaultId = id;
            return;
        }
        assignments.add(id);
        pendingDefault = id;
    }
    public void assignId() { assignId(targetId()); }

    /** Solid Color (ENT) */
    public void setSolidColor(char id, int color, int brightness) {
        setEffect(id, id + " ENT " + colorToHex(color) + " " + clamp(brightness, 0, 255));
    }
    public void setSolidColor(int color, int brightness) { setSolidColor(targetId(), color, brightness); }

    /** Classic Dual-Color Wave (ENTW) */
    public void setWaveMode(char id, int c1, int c2, int speedPercent, int brightness) {
        setEffect(id, id + " ENTW " + colorToHex(c1) + " " + colorToHex(c2) + " "
                + speedPercent + "% " + clamp(brightness, 0, 255));
    }
    public void setWaveMode(int c1, int c2, int speedPercent, int brightness) { setWaveMode(targetId(), c1, c2, speedPercent, brightness); }

    /** Police Strobe (ENTST) */
    public void setStrobeMode(char id, int c1, int c2, int speedPercent, int brightness) {
        setEffect(id, id + " ENTST " + colorToHex(c1) + " " + colorToHex(c2) + " "
                + speedPercent + "% " + clamp(brightness, 0, 255));
    }
    public void setStrobeMode(int c1, int c2, int speedPercent, int brightness) { setStrobeMode(targetId(), c1, c2, speedPercent, brightness); }

    /** Set individual LED (ENAT). The first pixel has index 1. */
    public void setIndividualLed(char id, int ledIndex, int color, int brightness) {
        if (ledIndex < 1) {
            warn("KIRIN pixel indices start at 1");
            return;
        }
        String key = id + " ENAT L" + ledIndex;
        String command = key + " " + colorToHex(color) + " " + clamp(brightness, 0, 255);
        if (validCommand(id, command)) queueState(key, command);
    }
    public void setIndividualLed(int ledIndex, int color, int brightness) { setIndividualLed(targetId(), ledIndex, color, brightness); }

    /** Trigger Buzzer (BENT) */
    public void beep(char id, int freqHz, int durationMs) {
        String command = id + " BENT " + freqHz + " " + durationMs;
        queueEvent(id, command, false);
    }
    public void beep(int freqHz, int durationMs) { beep(targetId(), freqHz, durationMs); }

    /** Prioritize OFF over ordinary effects without bypassing the shared write interval. */
    public void turnOff(char id) { setEffect(id, id + " ENF"); }
    public void turnOff() { turnOff(targetId()); }

    // ==========================================
    // Advanced V3 Engine API
    // ==========================================

    /**
     * Mode 5: Advanced Breath / Gradient (ENTB)
     * @param isAllPixels True for global breath, False for flowing gradient.
     * @param speedPercent Animation speed (100 is default).
     * @param easingA Non-linear easing factor (1.0 is linear, 2.0 is sharper).
     * @param brightness Max brightness (0-255).
     * @param colors One to four colors.
     */
    public void setBreathMode(char id, boolean isAllPixels, int speedPercent, double easingA, int brightness, int... colors) {
        if (colors == null || colors.length < 1 || colors.length > 4 || !Double.isFinite(easingA)) {
            warn("Invalid KIRIN breath colors or easing");
            return;
        }
        StringBuilder sb = new StringBuilder();
        sb.append(id).append(" ENTB ");
        if (isAllPixels) sb.append("ALL ");

        for (int color : colors) sb.append(colorToHex(color)).append(" ");
        sb.append(speedPercent).append("% ")
                .append(String.format(Locale.US, "a%.2f ", easingA))
                .append(clamp(brightness, 0, 255));
        setEffect(id, sb.toString());
    }
    public void setBreathMode(boolean isAllPixels, int speedPercent, double easingA, int brightness, int... colors) {
        setBreathMode(targetId(), isAllPixels, speedPercent, easingA, brightness, colors);
    }

    /**
     * Mode 6: Advanced Stripe Wave with Sub-pixel Anti-Aliasing (ENTW2)
     * @param width Width of each color band.
     * @param gap Gap between color bands.
     * @param dir Direction of flow.
     * @param antiAlias Enable sub-pixel cross-fade smoothing.
     * @param easingA Smoothing curve factor (effective only if antiAlias is true).
     * @param speedPercent Flow speed.
     * @param brightness Max brightness.
     * @param colors One to ten colors, subject to the 100-byte total command limit.
     */
    public void setAdvancedStripeWave(char id, double width, double gap, Direction dir, boolean antiAlias, double easingA, int speedPercent, int brightness, int... colors) {
        if (colors == null || colors.length < 1 || colors.length > 10 || dir == null
                || !Double.isFinite(width) || !Double.isFinite(gap) || (antiAlias && !Double.isFinite(easingA))) {
            warn("Invalid KIRIN stripe parameters");
            return;
        }
        StringBuilder sb = new StringBuilder();
        sb.append(id).append(" ENTW2 ");
        for (int color : colors) sb.append(colorToHex(color)).append(" ");
        sb.append(speedPercent).append("% ")
                .append(dir.code).append(" ")
                .append(String.format(Locale.US, "w%.2f ", width))
                .append(String.format(Locale.US, "s%.2f ", gap));

        if (antiAlias) {
            sb.append(String.format(Locale.US, "A%.2f ", easingA));
        }
        sb.append(clamp(brightness, 0, 255));
        setEffect(id, sb.toString());
    }
    public void setAdvancedStripeWave(double width, double gap, Direction dir, boolean antiAlias, double easingA, int speedPercent, int brightness, int... colors) {
        setAdvancedStripeWave(targetId(), width, gap, dir, antiAlias, easingA, speedPercent, brightness, colors);
    }

    /**
     * Mode 7A: Auto Smart Progress Bar (ENTPB)
     * Fires a one-shot filling animation (e.g. Laser blast, charging).
     *
     * @param c1 Fill color
     * @param c2 Background color
     * @param fillTimeSeconds Time to fill the bar.
     * @param accelA Acceleration curve (1.0 is linear).
     * @param fadeType How the bar disappears after filling.
     * @param holdTimeSeconds How long to hold at 100% full.
     * @param fadeTimeSeconds How long the fade/erase animation takes.
     * @param dir Fill direction.
     * @param brightness Max brightness.
     */
    public void triggerAutoProgressBar(char id, int c1, int c2, double fillTimeSeconds, double accelA, FadeType fadeType, double holdTimeSeconds, double fadeTimeSeconds, Direction dir, int brightness) {
        if (dir == null || fadeType == null || !Double.isFinite(fillTimeSeconds) || !Double.isFinite(accelA)
                || (fadeType != FadeType.NONE && (!Double.isFinite(holdTimeSeconds) || !Double.isFinite(fadeTimeSeconds)))) {
            warn("Invalid KIRIN automatic progress parameters");
            return;
        }
        String fadeStr = fadeType == FadeType.NONE ? "" : String.format(Locale.US, "%s%.2f-%.2f ", fadeType.code, holdTimeSeconds, fadeTimeSeconds);
        String cmd = String.format(Locale.US, "%c ENTPB %s %s T%.2f A%.2f %s%s %d",
                id, colorToHex(c1), colorToHex(c2), fillTimeSeconds, accelA, fadeStr, dir.code, clamp(brightness, 0, 255));
        queueEvent(id, cmd, true);
    }
    public void triggerAutoProgressBar(int c1, int c2, double fillTimeSeconds, double accelA, FadeType fadeType, double holdTimeSeconds, double fadeTimeSeconds, Direction dir, int brightness) {
        triggerAutoProgressBar(targetId(), c1, c2, fillTimeSeconds, accelA, fadeType, holdTimeSeconds, fadeTimeSeconds, dir, brightness);
    }

    /**
     * Mode 7B: Manual Progress Bar Accumulation (ENTPB M)
     * Adds units to the bar with a smooth animation.
     *
     * @param color Fill color
     * @param addUnits Number of grid units to add (Total is 10 units).
     * @param fillTimeSeconds Animation time for this addition.
     * @param accelA Acceleration curve.
     * @param dir Direction of accumulation.
     */
    public void addManualProgress(char id, int color, double addUnits, double fillTimeSeconds, double accelA, Direction dir, int brightness) {
        if (dir == null || !Double.isFinite(addUnits) || !Double.isFinite(fillTimeSeconds) || !Double.isFinite(accelA)) {
            warn("Invalid KIRIN manual progress parameters");
            return;
        }
        String cmd = String.format(Locale.US, "%c ENTPB M %s U%.2f T%.2f A%.2f %s %d",
                id, colorToHex(color), addUnits, fillTimeSeconds, accelA, dir.code, clamp(brightness, 0, 255));
        queueEvent(id, cmd, true);
    }
    public void addManualProgress(int color, double addUnits, double fillTimeSeconds, double accelA, Direction dir, int brightness) {
        addManualProgress(targetId(), color, addUnits, fillTimeSeconds, accelA, dir, brightness);
    }
}
