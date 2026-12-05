package org.firstinspires.ftc.teamcode.mechanisms;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public class Shooter implements Mechanism {
    public final NextMotor motor = new NextMotor("shooter1");
    public static double kP = 0.0;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kV = 0.0;
    public static double kS = 0.0;

    public Shooter() {
        motor.setDirection(NextMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        motor.getVelocityConstants()
                .withP(kP)
                .withI(kI)
                .withD(kD)
                .withV(kV)
                .withS(kS);
    }

    @Override
    public void periodic() {
        motor.getVelocityConstants()
                .withP(kP)
                .withI(kI)
                .withD(kD)
                .withV(kV)
                .withS(kS);
    }
}
