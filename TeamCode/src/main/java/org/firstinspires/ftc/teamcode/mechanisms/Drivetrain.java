package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;

import java.util.function.Supplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.robot.triggers.CommandGamepad;

public class Drivetrain implements Mechanism {
    private final NextMotor leftFront = new NextMotor("lf");
    private final NextMotor leftBack = new NextMotor("lb");
    private final NextMotor rightFront = new NextMotor("rf");
    private final NextMotor rightBack = new NextMotor("rb");

    public Drivetrain() {
        leftFront.setDirection(NextMotor.Direction.FORWARD);
        leftBack.setDirection(NextMotor.Direction.FORWARD);
        rightFront.setDirection(NextMotor.Direction.REVERSE);
        rightBack.setDirection(NextMotor.Direction.REVERSE);
    }

    public void startDrive(Gamepad gamepad, Supplier<Double> headingSupplier) {
        DriveCommands.mecanumDriveFieldCentric(
                leftFront,
                rightFront,
                leftBack,
                rightBack,
                gamepad,
                headingSupplier
        ).schedule();
    }
}
