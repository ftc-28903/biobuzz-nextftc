package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.units.Units;
import dev.nextftc.units.measuretypes.Angle;

public class Shooter implements Mechanism {
    private final NextMotor motor = new NextMotor("shooter1");
    public static double kP = 0.0;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kV = 0.0;
    public static double kS = 0.0;

    public static double veloTarget = 350;

    public boolean running = true;

    public Command offHold() { return infinite(() -> running = false).setEnd(endCondition -> running = true); }

    public Shooter() {
        motor.setDirection(NextMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        motor.getVelocityConstants()
                .withP(kP)
                .withI(kI)
                .withD(kD)
                .withV(kV)
                .withS(kS);


        //double gearRatio = 1.0 / 20.0;
        double gearRatio = 1.0;
        double gearedAnglePerCountRadians = (2.0 * Math.PI) / (28.0 * gearRatio);
        Angle gearedAnglePerCount = Units.Radians.of(gearedAnglePerCountRadians);
        motor.setAnglePerCount(gearedAnglePerCount);
    }

    @Override
    public void periodic() {
        motor.getVelocityConstants()
                .withP(kP)
                .withI(kI)
                .withD(kD)
                .withV(kV)
                .withS(kS);

        if (running) {
            motor.setVelocitySetpoint(Units.RadiansPerSecond.of(veloTarget));
        } else {
            motor.setVelocitySetpoint(Units.RadiansPerSecond.of(0));
        }

        Telemetry.log("shooter velocity (r/s)", motor.getEncoderVelocity());
        Telemetry.log("shooter target (r/s)", veloTarget);
        Telemetry.log("shooter running", running);
        Telemetry.log("shooter current", motor.getCurrent());
    }
}
