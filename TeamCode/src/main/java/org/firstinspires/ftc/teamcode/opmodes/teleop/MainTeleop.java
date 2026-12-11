package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.rev.RevColorSensorV3;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoPoses;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;

import dev.nextftc.hardware.lynx.NextLynxModule;
import dev.nextftc.robot.opmode.BlazeBulkReadHook;
import dev.nextftc.robot.opmode.BlazeOpMode;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.telemetry.Telemetry;

@NextTeleop(name = "MainTeleop")
public class MainTeleop extends NextOpMode {
    private final Robot robot;
    private CommandGamepad gp1;
    private CommandGamepad gp2;
    private final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    private double prevLoop;
    private boolean rampToggle = false;
    private final AutoPoses autoPoses;
    public MainTeleop(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.autoPoses = new AutoPoses();
        //robot.webcam.initialize(hardwareMap);
    }

    @Override
    public void disabledPeriodic() {
        //Telemetry.log("MainTeleop/CameraReadyState", robot.webcam.isReady());
    }

    @Override
    public void start() {
        robot.ramp.rampUp().schedule();
        //robot.webcam.setAprilTagEnabled(true);
        robot.intake.rumble = () -> gamepad1.rumble(500);
        robot.intake.start().schedule();
        gp1 = new CommandGamepad(gamepad1);
        gp2 = new CommandGamepad(gamepad2);
        robot.drivetrain.startDrive(gamepad1);
        gp1.leftTrigger().isOver(0.3).toggleOnTrue(robot.intake.runDetect());
        gp1.circle().whileTrue(robot.drivetrain.headingLock());
        gp1.cross().toggleOnTrue(robot.shooter.offHold());
        gp1.rightTrigger().isOver(0.3).whileTrue(robot.shoot());
        gp1.leftBumper().onTrue(instant(() -> {
            rampToggle = !rampToggle;
            if (rampToggle) {
                robot.ramp.rampDown().schedule();
            } else {
                robot.ramp.rampUp().schedule();
            }
        }));

        gp2.cross().onTrue(instant(() -> robot.pedro.follower().setPose(autoPoses.audienceFlowerResetPose)));
        gp2.leftBumper().toggleOnTrue(robot.shooter.overrideHold());
        prevLoop = System.currentTimeMillis();
    }

    @Override
    public void periodic() {
        panelsTelemetry.update();
        Telemetry.log("MainTeleop/Looptime", System.currentTimeMillis()-prevLoop);
        prevLoop = System.currentTimeMillis();
    }

    @Override
    public void end() {
        //robot.webcam.close();
    }
}
