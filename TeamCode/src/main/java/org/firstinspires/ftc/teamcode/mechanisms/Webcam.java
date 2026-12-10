
package org.firstinspires.ftc.teamcode.mechanisms;

import dev.nextftc.robot.Mechanism;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.Collections;
import java.util.List;

public class Webcam implements Mechanism {

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    // Camera mounting offsets (INCHES)
    // Replace with your actual measurements.

    private static final double CAMERA_FORWARD = 4.0;
    private static final double CAMERA_RIGHT = 3.0;
    private static final double CAMERA_UP = 7.0;

    // Camera mounting angles (DEGREES)

    private static final double CAMERA_YAW = 15.0;
    private static final double CAMERA_PITCH = -10.0;
    private static final double CAMERA_ROLL = 0.0;


    // Initialize webcam and AprilTag processor
    public void initialize(HardwareMap hardwareMap) {
        WebcamName webcam = hardwareMap.get(
                WebcamName.class,
                "Webcam 1"
        );

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setCameraPose(
                        new Position(
                                DistanceUnit.INCH,
                                CAMERA_RIGHT,  // X: + right
                                CAMERA_FORWARD,     // Y: + forward
                                CAMERA_UP,   // Z: + up
                                0
                        ),
                        new YawPitchRollAngles(
                                AngleUnit.DEGREES,
                                CAMERA_YAW,
                                CAMERA_PITCH,
                                CAMERA_ROLL,
                                0
                        )
                )
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .addProcessor(aprilTag)
                .build();
    }


    // Return all AprilTag detections
    public List<AprilTagDetection> getDetections() {
        if (aprilTag == null) {
            return Collections.emptyList();
        }

        return aprilTag.getDetections();
    }


    // Return the robot pose from a detection
    public Pose3D getRobotPose(AprilTagDetection detection) {
        if (detection == null) {
            return null;
        }

        return detection.robotPose;
    }


    // Check whether a detection has a valid robot pose
    public boolean hasRobotPose(AprilTagDetection detection) {
        return detection != null &&
                detection.robotPose != null;
    }


    // Check whether camera is streaming
    public boolean isReady() {

        return visionPortal != null &&
                visionPortal.getCameraState()
                        == VisionPortal.CameraState.STREAMING;
    }


    // Enable or disable AprilTag processing
    public void setAprilTagEnabled(boolean enabled) {
        if (visionPortal != null && aprilTag != null) {
            visionPortal.setProcessorEnabled(
                    aprilTag,
                    enabled
            );
        }
    }


    // Get camera state
    public VisionPortal.CameraState getCameraState() {
        if (visionPortal == null) {
            return null;
        }

        return visionPortal.getCameraState();
    }

    // regarding pose: to reset it IF ALLIANCE IS BLUE we should mirror it on x and y since we're just using red paths
    public Pose3D getRobotPose() {
        if (aprilTag == null) {
            return null;
        }

        List<AprilTagDetection> detections =
                aprilTag.getDetections();

        for (AprilTagDetection detection : detections) {
            if (detection.robotPose != null) {
                return detection.robotPose;
            }
        }

        return null;
    }


    // Shut down webcam
    public void close() {
        if (visionPortal != null) {
            visionPortal.close();

            visionPortal = null;
            aprilTag = null;
        }
    }
}
