package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class AutoPoses {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(55.1112, 8.9334, 270);
    public final Pose shootPoseAudience = poseFactory.of(58, 13.5, 270);
    public final Pose audienceFlowerPose = poseFactory.of(13, 46.5, 180);
    public final Pose audienceFlowerControl = poseFactory.of(51.4151, 38.7256, 0);
    public final Pose shootPoseFar = poseFactory.of(58, 125, 90);
    public final Pose shootPoseFarControl1 = poseFactory.of(41.4627, 45.0714, 0);
    public final Pose shootPoseFarControl2 = poseFactory.of(8.9452, 110.8951, 0);
    public final Pose farFlowerPose = poseFactory.of(47, 128.5, 90);
    public final Pose farFlowerControl1 = poseFactory.of(48.3624, 103.8143, 0);
    public final Pose farFlowerToShootControl = poseFactory.of(48.7174, 100.9575, 0);
    public final Pose parkPose = poseFactory.of(11, 122, 90);
    public final Pose audienceFlowerResetPose = poseFactory.of(8,34,180);

    public Path startToShootAudience() {
        return Paths.line(start, shootPoseAudience).linear(start, shootPoseAudience);
    }

    public Path shootAudienceToFlower() {
        return Paths.curve(shootPoseAudience, audienceFlowerControl, audienceFlowerPose).linear(shootPoseAudience, audienceFlowerPose);
    }

    public Path audienceFlowerToShootFar() {
        return Paths.curve(audienceFlowerPose, shootPoseFarControl1, shootPoseFarControl2, shootPoseFar).linear(audienceFlowerPose, shootPoseFar);
    }

    public Path shootFarToFlower() {
        return Paths.curve(shootPoseFar, farFlowerControl1, farFlowerPose).linear(shootPoseFar, farFlowerPose);
    }

    public Path farFlowerToShootFar() {
        return Paths.curve(farFlowerPose, farFlowerToShootControl, shootPoseFar).linear(farFlowerPose, shootPoseFar);
    }

    public Path shootFarToPark() {
        return Paths.line(shootPoseFar, parkPose).constant(parkPose);
    }
}
