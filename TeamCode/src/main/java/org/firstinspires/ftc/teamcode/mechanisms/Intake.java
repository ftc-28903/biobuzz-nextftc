package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.sensors.NextColorDistanceSensor;
import dev.nextftc.hardware.sensors.NextDistanceSensor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;

@Configurable
public class Intake implements Mechanism {
    private final NextMotor motor = new NextMotor("intake1");
    private final NextDistanceSensor colorSensor = new NextDistanceSensor("color_sensor");

    // panels configurable
    public static double DETECT_THRESHOLD = 80; // dist in mm
    public static double HOLD_DURATION_SEC = 0.5;

    public static double idleThrottle = 0.65;

    private final ElapsedTime detectTimer = new ElapsedTime();
    private boolean timingDetection = false;
    private double sensorDist = 1000;

    public Intake() {
        motor.setDirection(NextMotor.Direction.REVERSE);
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

    public Command start() {
        return instant(() -> motor.setThrottle(idleThrottle));
    }

    public Command run() {
        return infinite(() -> motor.setThrottle(1.0))
                .setStart(() -> timingDetection = false)
                .setEnd(endCondition -> motor.setThrottle(idleThrottle));
    }

    public Command stop() {
        return instant(() -> motor.setThrottle(0.0));
    }

    public Command runDetect() {
        return run().until(this::detectedForDuration);
    }

    @Override
    public void periodic() {
        Telemetry.log("Intake/TimingDetection", timingDetection);
        Telemetry.log("Intake/SensorDistance", sensorDist);
        Telemetry.log("Intake/Direction", motor.getDirection());
        Telemetry.log("Intake/Throttle", motor.getThrottle());
        Telemetry.log("Intake/Current", motor.getCurrent());
    }
}