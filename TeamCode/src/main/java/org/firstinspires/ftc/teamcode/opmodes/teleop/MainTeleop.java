package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "MainTeleop")
public class MainTeleop extends NextOpMode {
    private final Robot robot;
    private final CommandGamepad gp1 = new CommandGamepad(gamepad1);
    public MainTeleop(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
    }

    @Override
    public void start() {
        robot.drivetrain.startDrive(gamepad1, robot.pedro.follower());
        gp1.leftTrigger().isOver(0.4).toggleOnTrue(robot.intake.runDetect());
        gp1.cross().toggleOnTrue(robot.shooter.offHold());
    }

    @Override
    public void periodic() {

    }
}
