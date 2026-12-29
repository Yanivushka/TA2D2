package org.firstinspires.ftc.teamcode.TA2D2.PID;

/**
 * A PID controller with a constant Feedforward term (kF).
 * Useful for overcoming constant forces like gravity on an elevator/arm.
 */
public class PIDFController extends PIDController {

    /** Added to every output, whatever the error is. */
    private double kF = 0.0;

    public PIDFController(double kp, double ki, double kd, double sp, double pv) {
        super(kp, ki, kd, sp, pv);
    }

    public PIDFController(double kp, double ki, double kd, double kf) {
        this(kp, ki, kd, 0, 0);
        this.kF = kf;
    }

    /** Normal PID plus kF. */
    @Override
    public double calculate(double pv) {
        return super.calculate(pv) + kF;
    }

    @Override
    public double calculate(double pv, double sp) {
        setSetPoint(sp);
        return calculate(pv);
    }

    @Override
    public double calculate() {
        return calculate(getMeasuredValue());
    }

    /** @return kP, kI, kD, kF */
    @Override
    public double[] getCoefficients() {
        return new double[]{getP(), getI(), getD(), getkF()};
    }

    public void setPIDF(double kp, double ki, double kd, double kf) {
        super.setPID(kp, ki, kd);
        this.kF = kf;
    }

    public double getkF() {
        return kF;
    }

    public void setkF(double kF) {
        this.kF = kF;
    }
}