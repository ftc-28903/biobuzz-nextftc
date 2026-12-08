package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

@Configurable
public class Blocker implements Mechanism {
    private final NextServo servo = new NextServo("blocker");

    public static double rangeLower = 1500;
    public static double rangeUpper = 2000;

    public Blocker() {
        servo.setPwmRange(rangeLower,rangeUpper);
    }

    public Command unblock() { return infinite(() -> servo.setPosition(1)).setEnd(endCondition -> servo.setPosition(0)); }

    @Override
    public void periodic() {
        servo.setPwmRange(rangeLower,rangeUpper);
        Telemetry.log("blocker pos", servo.getPosition());
    }
}
