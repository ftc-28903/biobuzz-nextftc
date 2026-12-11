
package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Turn Multiplier Test")
public class PedroTest extends LinearOpMode {

    private DcMotorEx leftEncoder;
    private DcMotorEx rightEncoder;

    private int startLeft;
    private int startRight;

    private boolean started = false;

    @Override
    public void runOpMode() {

        leftEncoder = hardwareMap.get(DcMotorEx.class, "lb");
        rightEncoder = hardwareMap.get(DcMotorEx.class, "rf");

        // Match your drivetrain motor directions
        leftEncoder.setDirection(DcMotorSimple.Direction.REVERSE);
        rightEncoder.setDirection(DcMotorSimple.Direction.FORWARD);

        leftEncoder.setPower(0);
        rightEncoder.setPower(0);

        telemetry.addLine("TURN MULTIPLIER TEST");
        telemetry.addLine("Press START to begin.");
        telemetry.addLine("Robot will not drive automatically.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        startLeft = leftEncoder.getCurrentPosition();
        startRight = rightEncoder.getCurrentPosition();

        started = true;

        while (opModeIsActive()) {

            int leftDelta =
                    leftEncoder.getCurrentPosition() - startLeft;

            int rightDelta =
                    rightEncoder.getCurrentPosition() - startRight;

            // Apply your ThreeWheelConfig encoder directions:
            // Left = REVERSE
            // Right = FORWARD

            int correctedLeft = leftDelta;
            int correctedRight = rightDelta;

            int differentialTicks =
                    correctedLeft - correctedRight;

            telemetry.addLine("TURN MULTIPLIER TEST");
            telemetry.addLine("Rotate robot CCW exactly 360 degrees.");
            telemetry.addLine("Press A when finished.");

            telemetry.addData("Left raw ticks", leftDelta);
            telemetry.addData("Right raw ticks", rightDelta);

            telemetry.addData("Corrected left", correctedLeft);
            telemetry.addData("Corrected right", correctedRight);

            telemetry.addData("Differential ticks",
                    differentialTicks);

            telemetry.addData("Current angle estimate",
                    differentialTicks *
                            0.000159486 * 180.0 / Math.PI);

            if (gamepad1.a) {

                if (Math.abs(differentialTicks) > 0) {

                    double result =
                            (2.0 * Math.PI) /
                                    Math.abs(differentialTicks);

                    telemetry.addLine("CALIBRATION COMPLETE");
                    telemetry.addData(
                            "Suggested turnTicksToRadians",
                            "%.12f", result
                    );

                    telemetry.addData(
                            "Suggested scientific notation",
                            "%.8E", result
                    );

                } else {
                    telemetry.addLine(
                            "ERROR: No encoder movement detected!"
                    );
                }

                telemetry.update();
                break;
            }

            telemetry.update();
            idle();
        }

        while (opModeIsActive()) {
            idle();
        }
    }
}
