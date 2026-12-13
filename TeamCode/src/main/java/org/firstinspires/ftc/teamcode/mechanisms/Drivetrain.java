package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.function.Supplier;

import dev.nextftc.control.feedback.PIDController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

import org.firstinspires.ftc.teamcode.auto.ConstPoses;

import static java.lang.Math.*;

public class Drivetrain implements Mechanism {

    // Kept for telemetry / logging (current, temp, velocity, last throttle)
    private final NextMotor leftFront = new NextMotor("lf");
    private final NextMotor leftBack = new NextMotor("lb");
    private final NextMotor rightFront = new NextMotor("rf");
    private final NextMotor rightBack = new NextMotor("rb");

    private final Supplier<Follower> followerSupplier;

    // Aim lock tuning
    private static final double HEADING_KP = 1.2;
    private static final double HEADING_KI = 0.0;
    private static final double HEADING_KD = 0.08;
    private static final double MAX_CORRECTION = 0.6;
    private static final double MAX_INTEGRAL = 0.5;
    private static final double SHOOTER_HEADING_OFFSET = Math.PI; // radians; PI if the shooter faces the rear
    private static final double FIELD_MID_Y = 141.5 / 2.0;

    private final PIDController headingPid = new PIDController(HEADING_KP, HEADING_KI, HEADING_KD);

    private boolean headingLockEnabled = false;
    private boolean robotCentricEnabled = false;

    public Drivetrain(Supplier<Follower> followerSupplier) {
        this.followerSupplier = followerSupplier;
        headingPid.enableContinuousInput(-PI, PI);
        headingPid.setIntegratorRange(-MAX_INTEGRAL, MAX_INTEGRAL);
    }

    @Override
    public void periodic() {
        Telemetry.log("Drivetrain/LeftFront/Amperage", leftFront.getCurrent());
        Telemetry.log("Drivetrain/LeftBack/Amperage", leftBack.getCurrent());
        Telemetry.log("Drivetrain/RightFront/Amperage", rightFront.getCurrent());
        Telemetry.log("Drivetrain/RightBack/Amperage", rightBack.getCurrent());
    }

    public void startDrive(Gamepad gamepad) {
        infinite(() -> {
            Follower follower = followerSupplier.get();
            if (follower == null) {
                return;
            }

            Pose pose = follower.pose();
            if (pose == null) {
                follower.manual(0, 0, 0);
                return;
            }

            double forward = -gamepad.left_stick_y;
            double lateral = gamepad.left_stick_x;
            double turn = gamepad.right_stick_x;

            // Use PID turn output when heading lock is active and driver isn't manually turning
            if (headingLockEnabled && Math.abs(turn) < 0.05) {
                Pose targetPose = (pose.y() > FIELD_MID_Y)
                        ? ConstPoses.farCellPose
                        : ConstPoses.audienceCellPose;

                double targetHeading = atan2(
                        targetPose.y() - pose.y(),
                        targetPose.x() - pose.x()
                ) + SHOOTER_HEADING_OFFSET;

                // Shortest signed angle error in [-PI, PI]
                double error = atan2(
                        sin(targetHeading - pose.heading()),
                        cos(targetHeading - pose.heading())
                );

                // Matches: calculate(ComparableTimeMark timestamp, double error)
                double pidOutput = headingPid.calculate(error);
                turn = max(-MAX_CORRECTION, min(MAX_CORRECTION, pidOutput));
            } else {
                headingPid.reset();
            }

            if (robotCentricEnabled) {
                follower.manual(forward, lateral, turn);
            } else {
                DrivePowers powers = ManualDrive.fieldCentric(
                        forward,
                        lateral,
                        turn,
                        pose.heading()
                );
                follower.manual(powers);
            }
        }).schedule();
    }

    public Command headingLockHold() {
        return Commands.infinite(() -> {
                    headingLockEnabled = true;
                })
                .setEnd((endCondition) -> {
                    headingLockEnabled = false;
                    headingPid.reset();
                });
    }

    // Non-requiring commands so they never interrupt startDrive()
    public Command enableHeadingLock() {
        return Commands.instant(() -> {
            headingPid.reset();
            headingLockEnabled = true;
        });
    }

    public Command disableHeadingLock() {
        return Commands.instant(() -> {
            headingLockEnabled = false;
            headingPid.reset();
        });
    }

    public Command toggleHeadingLock() {
        return Commands.instant(() -> {
            headingPid.reset();
            headingLockEnabled = !headingLockEnabled;
        });
    }

    public Command enableRobotCentric() {
        return Commands.instant(() -> robotCentricEnabled = true);
    }

    public Command disableRobotCentric() {
        return Commands.instant(() -> robotCentricEnabled = false);
    }

    public Command toggleRobotCentric() {
        return Commands.instant(() -> robotCentricEnabled = !robotCentricEnabled);
    }
}