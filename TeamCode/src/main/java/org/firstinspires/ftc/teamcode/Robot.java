package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import androidx.annotation.NonNull;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.mechanisms.Blocker;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Ramp;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Webcam;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Set;

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.v2.pedro.PedroMechanism;

public class Robot implements NextRobot {
    public PedroMechanism pedro = new PedroMechanism(Constants::create);
    public Drivetrain drivetrain = new Drivetrain(() -> pedro.follower().pose());
    public Intake intake = new Intake();
    public Shooter shooter = new Shooter(() -> pedro.follower().pose());
    public Blocker blocker = new Blocker();
    //public Webcam webcam = new Webcam();
    public Ramp ramp = new Ramp();

    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return Set.of(pedro, drivetrain, intake, shooter, blocker, /*webcam,*/ ramp);
    }

    @Override
    public void periodic() {
        Pose pose = pedro.follower().pose();
        Telemetry.log("Robot/Pose", pose);
        Telemetry.log("FieldPose", new Pose(72 - pose.y(), pose.x() - 72, pose.heading() + Math.PI / 2));
    }

    public Command shoot() {
        return sequential(
                intake.stop(),
                parallel(
                        blocker.unblock(),
                        sequential(
                                waitMs(200),
                                intake.run()
                        )
                )
        )
                .requiring(intake, blocker);
    }
}
