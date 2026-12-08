package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.units.Units;
import dev.nextftc.units.measuretypes.Angle;

@Configurable
public class Shooter implements Mechanism {
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final NextMotor motor = new NextMotor("shooter1");
    public static double kP = 0.017;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kV = 0.0021;
    public static double kS = 0.0;

    public static double veloTarget = 250;

    public boolean running = true;

    public Command offHold() { return infinite(() -> running = false).setEnd(endCondition -> running = true); }

    public Shooter() {
        motor.setDirection(NextMotor.Direction.REVERSE);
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
        Telemetry.log("shooter throttle", motor.getThrottle());
        Telemetry.log("shooter direction", motor.getDirection().toString());

        panels.addData("shooter velocity", motor.getEncoderVelocity());
        panels.addData("shooter target", veloTarget);
        panels.addData("shooter throttle", motor.getThrottle());
    }
}
