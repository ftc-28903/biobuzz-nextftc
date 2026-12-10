package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

public class Ramp implements Mechanism {
    private final NextServo servo = new NextServo("ramp");
    public static double disengagePos = 0.1;
    public static double engagePos = 0.5;

    public Ramp() { }

    @Override
    public void periodic() {
        Telemetry.log("Ramp/ServoPosition", servo.getPosition());
    }

    public Command rampDown() {
        return instant(() -> servo.setPosition(engagePos));
    }

    public Command rampUp() {
        return instant(() -> servo.setPosition(disengagePos));
    }
}
