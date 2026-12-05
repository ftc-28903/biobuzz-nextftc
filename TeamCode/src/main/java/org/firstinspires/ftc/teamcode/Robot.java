package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Set;

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.v2.pedro.PedroMechanism;

public class Robot implements NextRobot {
    public PedroMechanism pedro = new PedroMechanism(Constants::create);
    public Drivetrain drivetrain = new Drivetrain();
    public Intake intake = new Intake();

    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return Set.of(pedro, drivetrain, intake);
    }
}
