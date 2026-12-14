package org.firstinspires.ftc.teamcode.biobuzz.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.biobuzz.config.RobotConfig;

/**
 * Thin state-to-command adapter for the V3 KIRIN LED module.
 * All rate limiting, state coalescing, refresh, and I2C backoff are handled inside {@link STM32LedModule}.
 */
public final class RearStatusLed {
    private final STM32LedModule module;
    private State queued;

    public enum State {
        INIT, DRIVE, AIMED, AIMED_LOCKED, LOCKED_ZERO, UNLOCKED, INTAKE, REVERSE, NO_FIRE,
        CAL_WAIT, CAL_RUNNING, CAL_DONE, FAULT, OFF
    }

    private RearStatusLed(STM32LedModule module) {
        this.module = module;
    }

    public static RearStatusLed open(HardwareMap map) {
        try {
            STM32LedModule module = map.tryGet(STM32LedModule.class, RobotConfig.REAR_STATUS_LED);
            if (module != null) {
                module.assignId('A');
                module.update();
            }
            return new RearStatusLed(module);
        } catch (RuntimeException unavailable) {
            return new RearStatusLed(null);
        }
    }

    public boolean configured() {
        return module != null;
    }

    private void queue(State state) {
        if (module == null || state == null || state == queued) return;
        queued = state;
        switch (state) {
            case INIT:
                module.setBreathMode(true, 40, 1.35, 55, 0x249BFF);
                break;
            case DRIVE:
                module.setSolidColor(0x165EFF, 45);
                break;
            case AIMED:
                module.setSolidColor(0x00E454, 72);
                break;
            case AIMED_LOCKED:
                module.setSolidColor(0x00E5FF, 72);
                break;
            case LOCKED_ZERO:
                module.setSolidColor(0xE0F7FF, 68);
                break;
            case UNLOCKED:
                module.setSolidColor(0xFFD000, 68);
                break;
            case INTAKE:
                module.setWaveMode(0x02CE94, 0x067471, 44, 68);
                break;
            case REVERSE:
                module.setSolidColor(0xEA27CF, 68);
                break;
            case NO_FIRE:
                module.setSolidColor(0xFF7100, 74);
                break;
            case CAL_WAIT:
                module.setSolidColor(0xF0B42A, 55);
                break;
            case CAL_RUNNING:
                module.setWaveMode(0x496FFF, 0x7D30CC, 42, 70);
                break;
            case CAL_DONE:
                module.setSolidColor(0x9BEDE2, 62);
                break;
            case FAULT:
                module.setSolidColor(0xFF2312, 72);
                break;
            case OFF:
                module.turnOff();
                break;
        }
    }

    public void show(State state) {
        queue(state);
        tick();
    }

    public void update(State desired) {
        queue(desired);
        tick();
    }

    public void tick() {
        if (module != null) module.update();
    }

    public void stop() {
        if (module == null) return;
        queued = State.OFF;
        module.turnOff();
        module.update();
    }
}
