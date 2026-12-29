package org.firstinspires.ftc.teamcode.TA2D2.PID;

/**
 * A PID controller with Kinematic Feedforward (kV, kA, kS).
 * kV: Velocity constant (Counteracts Back-EMF)
 * kA: Acceleration constant (Overcomes inertia)
 * kS: Static friction constant (Overcomes initial static friction)
 */
public class PIDFFController extends PIDController {

    private double kV = 0.0;
    private double kA = 0.0;
    private double kS = 0.0;

    public PIDFFController(double kp, double ki, double kd, double kv, double ka, double ks, double sp, double pv) {
        super(kp, ki, kd, sp, pv);
        this.kV = kv;
        this.kA = ka;
        this.kS = ks;
    }

    public PIDFFController(double kp, double ki, double kd, double kv, double ka, double ks) {
        this(kp, ki, kd, kv, ka, ks, 0, 0);
    }

    /** Normal PID plus the power we already expect to need for this speed. */
    @Override
    public double calculate(double pv) {
        double pidOutput = super.calculate(pv);
        double ffOutput = 0;

        double targetVelocity = 0;
        double targetAcceleration = 0;

        // Speed control: the target is the speed. Position control: use how fast the target moves.
        if (getControlType() == ControlType.VELOCITY) {
            targetVelocity = getSetPoint();
            targetAcceleration = getSetPointDerivative();
        } else if (getControlType() == ControlType.POSITION) {
            targetVelocity = getSetPointDerivative();
            targetAcceleration = getSetPointSecondDerivative();
        }

        // No feedforward when standing still, or kS would push for nothing
        if (Math.abs(targetVelocity) > 1E-6) {
            ffOutput = (kV * targetVelocity)
                    + (kA * targetAcceleration)
                    + (kS * Math.signum(targetVelocity));
        }

        return pidOutput + ffOutput;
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

    /** Changes only the feedforward gains. */
    public void setFeedforward(double kv, double ka, double ks) {
        this.kV = kv;
        this.kA = ka;
        this.kS = ks;
    }

    /** Changes all the gains. */
    public void setPIDFF(double kp, double ki, double kd, double kv, double ka, double ks) {
        super.setPID(kp, ki, kd);
        setFeedforward(kv, ka, ks);
    }

    public double getkV() { return kV; }
    public void setkV(double kV) { this.kV = kV; }

    public double getkA() { return kA; }
    public void setkA(double kA) { this.kA = kA; }

    public double getkS() { return kS; }
    public void setkS(double kS) { this.kS = kS; }
}