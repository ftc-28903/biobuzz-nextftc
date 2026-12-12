package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.function.Supplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.control.drive.DriveInput;
import dev.nextftc.control.drive.MecanumKinematics;
import dev.nextftc.control.drive.MecanumWheelPowers;

// import your ConstPoses here

import static java.lang.Math.*;

import org.firstinspires.ftc.teamcode.auto.ConstPoses;

public class Drivetrain implements Mechanism {

    private final NextMotor leftFront = new NextMotor("lf");
    private final NextMotor leftBack = new NextMotor("lb");
    private final NextMotor rightFront = new NextMotor("rf");
    private final NextMotor rightBack = new NextMotor("rb");

    private final Supplier<Pose> poseSupplier;

    private final MecanumKinematics kinematics = new MecanumKinematics();

    // Aim lock tuning
    private static final double HEADING_KP = 1.0;
    private static final double MAX_CORRECTION = 0.5;
    private static final double SHOOTER_HEADING_OFFSET = Math.PI; // radians; PI if the shooter faces the rear
    private static final double FIELD_MID_Y = 141.5 / 2;

    private boolean headingLockEnabled = false;
    private boolean robotCentricEnabled = false;

    public Drivetrain(Supplier<Pose> poseSupplier) {
        this.poseSupplier = poseSupplier;

        leftFront.setDirection(NextMotor.Direction.FORWARD);
        leftBack.setDirection(NextMotor.Direction.FORWARD);
        rightFront.setDirection(NextMotor.Direction.REVERSE);
        rightBack.setDirection(NextMotor.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    public void startDrive(Gamepad gamepad) {
        infinite(() -> {
            Pose pose = poseSupplier.get();

            if (pose == null) {
                stopMotors();
                return;
            }

            double heading = pose.heading();

            // Joystick translation
            double rawY = gamepad.left_stick_x;
            double rawX = gamepad.left_stick_y;

            double x;
            double y;

            if (robotCentricEnabled) {
                // Robot-centric
                x = rawY;
                y = rawX;
            } else {
                // Field-centric
                double c = cos(-heading);
                double sinH = sin(-heading);

                x = rawX * sinH + rawY * c;
                y = rawX * c - rawY * sinH;
            }

            // Manual rotation
            double turn = gamepad.right_stick_x;
            double rotation = turn;

            // Aim at the goal unless the driver is turning
            if (headingLockEnabled && turn == 0) {
                Pose targetPose = ConstPoses.audienceCellPose;
                if (pose.y() > FIELD_MID_Y) {
                    targetPose = ConstPoses.farCellPose;
                }

                double targetHeading = atan2(
                        targetPose.y() - pose.y(),
                        targetPose.x() - pose.x()
                ) + SHOOTER_HEADING_OFFSET;

                double error = atan2(
                        sin(targetHeading - heading),
                        cos(targetHeading - heading)
                );

                rotation = max(-MAX_CORRECTION, min(MAX_CORRECTION, HEADING_KP * error));
            }

            applyDrive(x, y, rotation);

        }).schedule();
    }

    public Command headingLock() {
        return infinite(() -> headingLockEnabled = true)
                .setEnd((endCondition) -> headingLockEnabled = false);
    }

    public Command robotCentric() {
        return infinite(() -> robotCentricEnabled = true)
                .setEnd((endCondition) -> robotCentricEnabled = false);
    }

    private void applyDrive(double x, double y, double rotation) {
        MecanumWheelPowers powers = kinematics.calculate(
                new DriveInput(x, y, rotation)
        );

        leftFront.setThrottle(powers.getFrontLeft());
        rightFront.setThrottle(powers.getFrontRight());
        leftBack.setThrottle(powers.getBackLeft());
        rightBack.setThrottle(powers.getBackRight());
    }

    private void stopMotors() {
        leftFront.setThrottle(0);
        leftBack.setThrottle(0);
        rightFront.setThrottle(0);
        rightBack.setThrottle(0);
    }
}