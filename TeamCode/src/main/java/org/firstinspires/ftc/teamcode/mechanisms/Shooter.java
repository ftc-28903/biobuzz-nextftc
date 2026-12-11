package org.firstinspires.ftc.teamcode.mechanisms;

import static com.pedropathing.ivy.commands.Commands.waitUntil;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.auto.ConstPoses;
import org.firstinspires.ftc.teamcode.utils.ShooterCurve;

import java.util.function.Supplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.units.Units;
import dev.nextftc.units.measuretypes.Angle;

@Configurable
public class Shooter implements Mechanism {
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final NextMotor motor = new NextMotor("shooter1");
    private final Supplier<Pose> poseSupplier;
    public static double kP = 0.017;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kV = 0.0021;
    public static double kS = 0.0;

    public static double veloTarget = 250;
    public static boolean manualOverride = false;
    public static double manualOverrideVelo = 250;
    public static boolean manualDistanceBool = false;
    public static double manualDistance = 0;

    public boolean running = true;

    public Command offHold() { return infinite(() -> running = false).setEnd(endCondition -> running = true); }
    public Command overrideHold() { return infinite(() -> manualOverride = true).setEnd(endCondition -> manualOverride = false); }
    public Command waitForSpinUp() { return waitUntil(() -> motor.getEncoderVelocity().getMagnitude() > veloTarget-20); }

    public Shooter(Supplier<Pose> poseSupplier) {
        this.poseSupplier = poseSupplier;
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
        Pose pose = poseSupplier.get();
        if (pose != null) {
            Telemetry.log("Shooter/PoseValid", true);
            Pose targetPose = ConstPoses.audienceCellPose;
            if (pose.y() > 141.5/2) {
                targetPose = ConstPoses.farCellPose;
            }

            double shooterOffset = -3.3; // positive is forward

            double heading = pose.heading();
            double shooterX = pose.x() + shooterOffset*Math.cos(heading);
            double shooterY = pose.y() + shooterOffset*Math.sin(heading);

            double distance = Math.hypot(
                    targetPose.x() - shooterX,
                    targetPose.y() - shooterY
            );
            if (manualDistanceBool) {
                distance = manualDistance;
            }

            veloTarget = ShooterCurve.getVelocityFromDistance(distance);
            Telemetry.log("Shooter/Distance", distance);
            Telemetry.log("Shooter/RobotX", pose.x());
            Telemetry.log("Shooter/RobotY", pose.y());
            Telemetry.log("Shooter/TargetX", targetPose.x());
            Telemetry.log("Shooter/TargetY", targetPose.y());
        } else {
            Telemetry.log("Shooter/PoseValid", false);
        }

        if (manualOverride) {
            veloTarget = manualOverrideVelo;
        }

        if (running) {
            motor.setVelocitySetpoint(Units.RadiansPerSecond.of(veloTarget));
        } else {
            motor.setVelocitySetpoint(Units.RadiansPerSecond.of(0));
        }

        Telemetry.log("Shooter/Velocity", motor.getEncoderVelocity());
        Telemetry.log("Shooter/TargetVelocity", veloTarget);
        Telemetry.log("Shooter/Running", running);
        Telemetry.log("Shooter/Current", motor.getCurrent());
        Telemetry.log("Shooter/Throttle", motor.getThrottle());
        Telemetry.log("Shooter/Direction", motor.getDirection().toString());
        Telemetry.log("Shooter/ManualOverride", manualOverride);
        Telemetry.log("Shooter/ManualDistance", manualDistanceBool);

        panels.addData("shooter velocity", motor.getEncoderVelocity());
        panels.addData("shooter target", veloTarget);
        panels.addData("shooter throttle", motor.getThrottle());
    }
}
