package org.firstinspires.ftc.teamcode.TA2D2.PID;

/**
 * Defines the operating mode of the PID controller.
 * This determines how the Feedforward controller interprets the setpoint
 * (whether the target is a position to reach or a velocity to maintain).
 */
public enum ControlType {
    /** The target is a place to reach, like an arm angle. */
    POSITION,
    /** The target is a speed to hold, like a flywheel. */
    VELOCITY
}