package org.firstinspires.ftc.teamcode.TA2D2.PID;

/**
 * This is a PID controller (https://en.wikipedia.org/wiki/PID_controller)
 * for your robot. Internally, it performs all the calculations for you.
 * You need to tune your values to the appropriate amounts in order
 * to properly utilize these calculations.
 * <p>
 * The equation we will use is:
 * u(t) = kP * e(t) + kI * int(0,t)[e(t')dt'] + kD * e'(t)
 * where e(t) = r(t) - y(t) and r(t) is the setpoint and y(t) is the
 * measured value. If we consider e(t) the positional error, then
 * int(0,t)[e(t')dt'] is the total error and e'(t) is the velocity error.
 */
public class PIDController {

    // Gains: kP = now, kI = errors that add up over time, kD = how fast the error changes
    private double kP, kI, kD;
    private double setPoint;
    private double measuredValue;
    // Limits of the summed error
    private double minIntegral, maxIntegral;

    // errorVal_p = the error, errorVal_v = how fast it changes
    private double errorVal_p;
    private double errorVal_v;

    private double totalError;
    private double prevErrorVal;

    // Setpoint tracking for Feedforward kinematics
    private double prevSetPoint;
    private double setPointDerivative;
    private double prevSetPointDerivative;
    private double setPointSecondDerivative;

    // How close counts as "at the set point"
    private double errorTolerance_p = 0.05;
    private double errorTolerance_v = Double.POSITIVE_INFINITY;

    // All times are in seconds
    private double lastTimeStamp;
    private double firstTimeStep;
    private double timeout = 2;

    private double runTime;
    private double period;
    private boolean hasCalculated;
    // The speed of the error needs two measurements
    private boolean hasVelocity;

    private ControlType controlType = ControlType.VELOCITY;

    /**
     * The base constructor for the PID controller
     */
    public PIDController(double kp, double ki, double kd) {
        this(kp, ki, kd, 0, 0);
    }

    /**
     * This is the full constructor for the PID controller.
     *
     * @param sp The setpoint of the pid control loop.
     * @param pv The measured value of the pid control loop. We want sp = pv, or to the degree
     * such that sp - pv, or e(t) < tolerance.
     */
    public PIDController(double kp, double ki, double kd, double sp, double pv) {
        kP = kp;
        kI = ki;
        kD = kd;

        setPoint = sp;
        measuredValue = pv;

        minIntegral = -1.0;
        maxIntegral = 1.0;

        lastTimeStamp = 0;
        period = 0;

        errorVal_p = setPoint - measuredValue;
        reset();
    }

    /** Forgets the past. Call before starting a new movement. */
    public void reset() {
        totalError = 0;
        prevErrorVal = 0;
        lastTimeStamp = 0;
        firstTimeStep = 0;
        runTime = 0;
        period = 0;
        errorVal_v = 0;
        hasCalculated = false;
        hasVelocity = false;

        prevSetPoint = setPoint;
        setPointDerivative = 0;
        prevSetPointDerivative = 0;
        setPointSecondDerivative = 0;
    }

    /**
     * Calculates the next output of the PID controller.
     *
     * @param pv The given measured value.
     * @param sp The given setpoint.
     * @return the next output using the given measured value.
     */
    public double calculate(double pv, double sp) {
        setSetPoint(sp);
        return calculate(pv);
    }

    /**
     * Calculates the next output of the PID controller.
     */
    public double calculate() {
        return calculate(measuredValue);
    }

    /**
     * Calculates the control value, u(t).
     *
     * @param pv The current measurement of the process variable.
     * @return the value produced by u(t).
     */
    public double calculate(double pv) {
        prevErrorVal = errorVal_p;
        measuredValue = pv;
        errorVal_p = setPoint - measuredValue;
        hasCalculated = true;

        double currentTimeStamp = (double) System.nanoTime() / 1E9;
        
        // Handle the very first loop to prevent division by zero
        if (lastTimeStamp == 0) {
            lastTimeStamp = currentTimeStamp;
            firstTimeStep = currentTimeStamp;
            prevSetPoint = setPoint;
            return kP * errorVal_p; 
        }
        
        period = currentTimeStamp - lastTimeStamp;
        runTime = currentTimeStamp - firstTimeStep;
        lastTimeStamp = currentTimeStamp;

        if (period > 1E-6) {
            errorVal_v = (errorVal_p - prevErrorVal) / period;
            hasVelocity = true;
            
            // Track how fast the target is moving for feedforward predictions
            setPointDerivative = (setPoint - prevSetPoint) / period;
            setPointSecondDerivative = (setPointDerivative - prevSetPointDerivative) / period;
        } else {
            errorVal_v = 0;
            setPointDerivative = 0;
            setPointSecondDerivative = 0;
        }

        prevSetPoint = setPoint;
        prevSetPointDerivative = setPointDerivative;

        /*
        if total error is the integral from 0 to t of e(t')dt', and
        e(t) = sp - pv, then the total error, E(t), equals sp*t - pv*t.
        */
        totalError += errorVal_p * period;
        
        // Anti-windup clamping
        totalError = Math.max(minIntegral, Math.min(maxIntegral, totalError));

        return (kP * errorVal_p) + (kI * totalError) + (kD * errorVal_v);
    }

    // --- Getters and Setters ---

    /** Position or speed. Only matters for the feedforward controllers. */
    public void setControlType(ControlType type) {
        this.controlType = type;
    }

    public ControlType getControlType() {
        return controlType;
    }

    /** How close the error, and its speed, must be for atSetPoint. */
    public void setTolerance(double positionTolerance, double velocityTolerance) {
        errorTolerance_p = positionTolerance;
        errorTolerance_v = velocityTolerance;
    }

    public void setTolerance(double positionTolerance) {
        setTolerance(positionTolerance, Double.POSITIVE_INFINITY);
    }

    public double getSetPoint() {
        return setPoint;
    }

    public void setSetPoint(double sp) {
        setPoint = sp;
    }

    /** How fast the target itself is moving. */
    public double getSetPointDerivative() {
        return setPointDerivative;
    }

    /** How fast the target itself is accelerating. */
    public double getSetPointSecondDerivative() {
        return setPointSecondDerivative;
    }

    /**
     * @return true only when the last measurement was really within tolerance.
     * Always false before the first calculate() after construction or reset().
     * With a velocity tolerance it needs a second calculate(), because the speed is unknown before that.
     */
    public boolean atSetPoint() {
        return hasCalculated
                && Math.abs(errorVal_p) < errorTolerance_p
                && (errorTolerance_v == Double.POSITIVE_INFINITY
                        || (hasVelocity && Math.abs(errorVal_v) < errorTolerance_v));
    }

    /** @return true when the controller has been running longer than its timeout. */
    public boolean isTimedOut() {
        return runTime >= timeout;
    }

    /** @return kP, kI, kD */
    public double[] getCoefficients() {
        return new double[]{kP, kI, kD};
    }

    public double getPositionError() {
        return errorVal_p;
    }

    public double getVelocityError() {
        return errorVal_v;
    }

    /** @return position tolerance, velocity tolerance */
    public double[] getTolerance() {
        return new double[]{errorTolerance_p, errorTolerance_v};
    }

    public void setPID(double kp, double ki, double kd) {
        kP = kp;
        kI = ki;
        kD = kd;
    }

    /** Limits the summed error, so kI can't build up too much power (windup). */
    public void setIntegrationBounds(double integralMin, double integralMax) {
        minIntegral = integralMin;
        maxIntegral = integralMax;
    }

    /** Clears only the part that kI uses. */
    public void clearTotalError() {
        totalError = 0;
    }

    public double getP() { return kP; }
    public void setP(double kp) { kP = kp; }

    public double getI() { return kI; }
    public void setI(double ki) { kI = ki; }

    public double getD() { return kD; }
    public void setD(double kd) { kD = kd; }

    /** Seconds between the last two calculations. */
    public double getPeriod() { return period; }
    
    /** Seconds until isTimedOut becomes true. */
    public double getTimeout() { return timeout; }
    public void setTimeout(double timeout) { this.timeout = timeout; }
    
    /** Seconds since the first calculation after a reset. */
    public double getRunTime() { return runTime; }
    
    public double getMeasuredValue() { return measuredValue; }
    public void setMeasuredValue(double measuredValue) { this.measuredValue = measuredValue; }
}