package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.sensors.NextColorDistanceSensor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

public class Intake implements Mechanism {
    private final NextMotor motor = new NextMotor("intake1");
    private final NextColorDistanceSensor colorSensor = new NextColorDistanceSensor("color_sensor");

    // panels configurable
    public static double DETECT_THRESHOLD = 50; // dist in mm
    public static double HOLD_DURATION_SEC = 0.5;

    private final ElapsedTime detectTimer = new ElapsedTime();
    private boolean timingDetection = false;
    private double sensorDist = 1000;

    public Intake() {
        motor.setDirection(NextMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
    }

    private boolean distDetected() {
        double dist = colorSensor.getDistance(DistanceUnit.MM);
        sensorDist = dist;
        return dist <= DETECT_THRESHOLD;
    }

    public boolean detectedForDuration() {
        if (distDetected()) {
            if (!timingDetection) {
                detectTimer.reset();
                timingDetection = true;
            }
            return detectTimer.seconds() >= HOLD_DURATION_SEC;
        } else {
            timingDetection = false;
            return false;
        }
    }

    public Command run() {
        return infinite(() -> motor.setThrottle(1.0))
                .setStart(() -> timingDetection = false)
                .setEnd(endCondition -> motor.setThrottle(0.0));
    }

    public Command runDetect() {
        return run().until(this::detectedForDuration);
    }

    @Override
    public void periodic() {
        Telemetry.log("intake detect", timingDetection);
        Telemetry.log("intake distance", sensorDist);
        Telemetry.log("intake throttle", motor.getThrottle());
        Telemetry.log("intake current", motor.getCurrent());
    }
}