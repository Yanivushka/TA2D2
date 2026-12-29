package org.firstinspires.ftc.teamcode.TA2D2.Gamepads;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.TA2D2.DebugUtils;

import java.util.EnumMap;
import java.util.Map;
import java.util.concurrent.TimeUnit;

/**
 * Utility wrapper around {@link Gamepad} to make edge detection and
 * state queries easy and readable.
 *
 * Call {@link #update(Gamepad)} once per loop, then use the query methods.
 */
public class GamepadEx {

    // The real gamepad. Rumble must go here, the copies below never reach the Driver Station.
    private Gamepad source;

    // This loop and the last loop. Comparing them shows what was just pressed or released.
    private final Gamepad current = new Gamepad();
    private final Gamepad previous = new Gamepad();

    // Per-button press start times (for hold duration)
    private final Map<GamepadKeys.Button, Long> buttonPressStartTimes =
            new EnumMap<>(GamepadKeys.Button.class);

    public GamepadEx(Gamepad gamepad) {
        source = gamepad;
        if (gamepad != null) {
            current.copy(gamepad);
            previous.copy(gamepad);
        }
    }

    /**
     * Must be called at the start of each loop with the latest {@link Gamepad} instance.
     */
    public void update(Gamepad gamepad) {
        previous.copy(current);
        if (gamepad != null) {
            source = gamepad;
            current.copy(gamepad);
        }

        long now = System.nanoTime();
        for (GamepadKeys.Button button : GamepadKeys.Button.values()) {
            if (!getButton(button)) {
                buttonPressStartTimes.remove(button);
            } else if (!buttonPressStartTimes.containsKey(button)) {
                buttonPressStartTimes.put(button, now);
            }
        }
    }

    /** True as long as the button is held. */
    public boolean getButton(GamepadKeys.Button button) {
        return getButtonState(current, button);
    }

    /** True only in the loop where the button went down. */
    public boolean justPressedButton(GamepadKeys.Button button) {
        return getButtonState(current, button) && !getButtonState(previous, button);
    }

    /** True only in the loop where the button was let go. */
    public boolean justReleased(GamepadKeys.Button button) {
        return !getButtonState(current, button) && getButtonState(previous, button);
    }

    /** Finds the SDK field that belongs to the button. */
    private static boolean getButtonState(Gamepad gp, GamepadKeys.Button button) {
        if (gp == null || button == null) {
            return false;
        }

        switch (button) {
            case CROSS:
                return gp.cross;
            case CIRCLE:
                return gp.circle;
            case TRIANGLE:
                return gp.triangle;
            case SQUARE:
                return gp.square;
            case LEFT_BUMPER:
                return gp.left_bumper;
            case RIGHT_BUMPER:
                return gp.right_bumper;
            case DPAD_UP:
                return gp.dpad_up;
            case DPAD_DOWN:
                return gp.dpad_down;
            case DPAD_LEFT:
                return gp.dpad_left;
            case DPAD_RIGHT:
                return gp.dpad_right;
            case BACK:
                return gp.back;
            case START:
                return gp.start;
            case LEFT_STICK_BUTTON:
                return gp.left_stick_button;
            case RIGHT_STICK_BUTTON:
                return gp.right_stick_button;
            default:
                return false;
        }
    }

    /** Stick position from -1 to 1. Up and right are positive. */
    public double getStick(GamepadKeys.Stick stick) {
        if (stick == null) {
            return 0.0;
        }

        switch (stick) {
            case LEFT_STICK_X:
                return current.left_stick_x;
            case LEFT_STICK_Y:
                // Invert Y so forward is positive
                return -current.left_stick_y;
            case RIGHT_STICK_X:
                return current.right_stick_x;
            case RIGHT_STICK_Y:
                return -current.right_stick_y;
            default:
                return 0.0;
        }
    }

    /** True when the stick moved since the last loop. */
    public boolean stateChangedStick(GamepadKeys.Stick stick) {
        if (stick == null) {
            return false;
        }

        switch (stick) {
            case LEFT_STICK_X:
                return current.left_stick_x != previous.left_stick_x;
            case LEFT_STICK_Y:
                return current.left_stick_y != previous.left_stick_y;
            case RIGHT_STICK_X:
                return current.right_stick_x != previous.right_stick_x;
            case RIGHT_STICK_Y:
                return current.right_stick_y != previous.right_stick_y;
            default:
                return false;
        }
    }

    /** How far the trigger is pressed, from 0 to 1. */
    public double getTrigger(GamepadKeys.Trigger trigger) {
        if (trigger == null) {
            return 0.0;
        }

        switch (trigger) {
            case LEFT_TRIGGER:
                return current.left_trigger;
            case RIGHT_TRIGGER:
                return current.right_trigger;
            default:
                return 0.0;
        }
    }

    /** True only in the loop where the trigger passed the threshold. */
    public boolean justPressedTrigger(GamepadKeys.Trigger trigger, double threshold) {
        double currentValue = getTrigger(trigger);
        double previousValue;

        if (trigger == GamepadKeys.Trigger.LEFT_TRIGGER) {
            previousValue = previous.left_trigger;
        } else if (trigger == GamepadKeys.Trigger.RIGHT_TRIGGER) {
            previousValue = previous.right_trigger;
        } else {
            previousValue = 0.0;
        }

        return currentValue > threshold && previousValue <= threshold;
    }

    /**
     * Returns how long (in ms) the given button has been held down.
     * Returns 0 if it is not currently pressed.
     */
    public long getButtonHoldDuration(GamepadKeys.Button button) {
        Long startTime = button == null ? null : buttonPressStartTimes.get(button);
        return startTime == null ? 0L : TimeUnit.NANOSECONDS.toMillis(System.nanoTime() - startTime);
    }

    /** Shows the raw stick and trigger values. */
    public void debugGamepadState(Telemetry telemetry, boolean debugMode) {
        DebugUtils.logDebug(telemetry, debugMode, "GamepadEx", "Left Stick X", current.left_stick_x);
        DebugUtils.logDebug(telemetry, debugMode, "GamepadEx", "Left Stick Y", current.left_stick_y);
        DebugUtils.logDebug(telemetry, debugMode, "GamepadEx", "Right Stick X", current.right_stick_x);
        DebugUtils.logDebug(telemetry, debugMode, "GamepadEx", "Right Stick Y", current.right_stick_y);
        DebugUtils.logDebug(telemetry, debugMode, "GamepadEx", "Left Trigger", current.left_trigger);
        DebugUtils.logDebug(telemetry, debugMode, "GamepadEx", "Right Trigger", current.right_trigger);
    }
    /**
     * Rumbles the controller for a fixed duration.
     * @param durationMs The length of the rumble in milliseconds.
     */
    public void rumble(int durationMs) {
        if (source != null) source.rumble(durationMs);
    }

    /**
     * Rumbles the controller with specific intensities for each side.
     * @param rumble1 Intensity of the first rumble motor (0.0 to 1.0).
     * @param rumble2 Intensity of the second rumble motor (0.0 to 1.0).
     * @param durationMs The length of the rumble in milliseconds.
     */
    public void rumble(double rumble1, double rumble2, int durationMs) {
        if (source != null) source.rumble(rumble1, rumble2, durationMs);
    }

    /**
     * Returns true if the gamepad is currently rumbling.
     */
    public boolean isRumbling() {
        return source != null && source.isRumbling();
    }

    /**
     * Immediately stops any ongoing rumble.
     */
    public void stopRumble() {
        if (source != null) source.stopRumble();
    }
}
