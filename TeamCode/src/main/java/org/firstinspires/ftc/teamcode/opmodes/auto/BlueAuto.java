package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AllianceColor;
import org.firstinspires.ftc.teamcode.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.auto.AutoPoses;
import org.firstinspires.ftc.teamcode.auto.AutoStorage;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous(name = "BlueAuto")
public class BlueAuto extends NextOpMode {
    private final Robot robot;
    private final AutoPoses autoPoses;
    private final AutoCommands autoCommands;

    public BlueAuto(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        AutoStorage.allianceColor = AllianceColor.BLUE;
        this.robot = robot;
        this.autoPoses = new AutoPoses();
        this.autoCommands = new AutoCommands(robot, autoPoses, robot.pedro.follower());
    }

    @Override
    public void start() {
        robot.pedro.follower().setPose(autoPoses.startAudience);
        autoCommands.twoTipAuto().schedule();
    }
}
