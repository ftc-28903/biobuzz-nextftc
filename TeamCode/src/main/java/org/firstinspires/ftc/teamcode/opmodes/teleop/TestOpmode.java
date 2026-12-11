package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@TeleOp(name = "LF Encoder Test", group = "Test")
public class TestOpmode extends LinearOpMode {

    private IMU lf;

    @Override
    public void runOpMode() {

        // Initialize motor
        lf = hardwareMap.get(IMU.class, "imu");

        telemetry.addLine("LF Encoder Test Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Read encoder position
            YawPitchRollAngles encoderPosition = lf.getRobotYawPitchRollAngles();

            // Display on Driver Station
            telemetry.addData("LF Encoder Position", encoderPosition);
            telemetry.update();
        }
    }
}