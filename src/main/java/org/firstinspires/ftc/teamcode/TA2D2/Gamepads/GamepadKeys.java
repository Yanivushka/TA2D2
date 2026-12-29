package org.firstinspires.ftc.teamcode.TA2D2.Gamepads;

/**
 * Strongly-typed representation of the logical controls on a gamepad.
 */
public final class GamepadKeys {

    /**
     * Face buttons, bumpers, D-pad inputs, stick buttons, START/BACK.
     */
    public enum Button {
        CROSS,
        TRIANGLE,
        CIRCLE,
        SQUARE,
        LEFT_BUMPER,
        RIGHT_BUMPER,
        BACK,
        START,
        DPAD_UP,
        DPAD_DOWN,
        DPAD_LEFT,
        DPAD_RIGHT,
        LEFT_STICK_BUTTON,
        RIGHT_STICK_BUTTON
    }

    /**
     * Analog triggers.
     */
    public enum Trigger {
        LEFT_TRIGGER,
        RIGHT_TRIGGER
    }

    /**
     * Axes of analog sticks.
     */
    public enum Stick {
        LEFT_STICK_X,
        RIGHT_STICK_X,
        LEFT_STICK_Y,
        RIGHT_STICK_Y
    }

    private GamepadKeys() {
        // Not instantiable
    }
}
