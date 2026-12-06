package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class Blocker implements Mechanism {
    private final NextServo servo = new NextServo("blocker");

    public static double rangeLower = 500;
    public static double rangeUpper = 2500;

    public Blocker() {
        servo.setPwmRange(rangeLower,rangeUpper);
        servo.setPosition(0);
    }

    public Command unblock() { return infinite(() -> servo.setPosition(1)).setEnd(endCondition -> servo.setPosition(0)); }
}
