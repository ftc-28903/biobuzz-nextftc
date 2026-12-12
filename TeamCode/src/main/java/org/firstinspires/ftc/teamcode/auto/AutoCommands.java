package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.Robot;

public class AutoCommands {
    private Robot robot;
    private AutoPoses autoPoses;
    private Follower follower;

    public static double shootDelay = 3000;
    public static double rampWait = 2500;

    public AutoCommands(Robot robot, AutoPoses autoPoses, Follower follower) {
        this.robot = robot;
        this.autoPoses = autoPoses;
        this.follower = follower;
    }

    public Command oneTipAuto() {
        return sequential(
                follow(follower, autoPoses.startToShootAudience()),
                robot.shooter.waitForSpinUp(),
                robot.shoot().raceWith(waitMs(shootDelay)),
                follow(follower, autoPoses.shootAudienceToParkClose())
        );
    }

    public Command farParkAuto() {
        return sequential(
            follow(follower, autoPoses.startFarToFarPark())
        );
    }

    public Command twoTipAuto() {
        return sequential(
                follow(follower, autoPoses.startToShootAudience()),
                // shooter spinup
                robot.shooter.waitForSpinUp(),
                robot.shoot().raceWith(waitMs(shootDelay)),
                robot.ramp.rampDown(),
                follow(follower, autoPoses.shootAudienceToFlower()),
                robot.intake.run().raceWith(waitMs(rampWait)),
                parallel(
                        sequential(
                                waitMs(700),
                                robot.ramp.rampUp()
                        ),
                        follow(follower, autoPoses.audienceFlowerToShootFar())
                ),
                // flower intake
                robot.shoot().raceWith(waitMs(shootDelay)),
                parallel(
                        robot.ramp.rampDown(),
                        follow(follower, autoPoses.shootFarToFlower())
                ),
                // flower intake
                robot.intake.run().raceWith(waitMs(rampWait)),
                follow(follower, autoPoses.farFlowerToShootFar()),
                robot.ramp.rampUp(),
                robot.shoot().raceWith(waitMs(shootDelay)),
                follow(follower, autoPoses.shootFarToPark())
        );
    }
}
