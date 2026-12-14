package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Autonomous
public class AprilTagTest extends LinearDragonMaidOpMode {

    AprilTagWebcam webcam = new AprilTagWebcam();


    @Override
    public void runOpMode() throws InterruptedException {
        webcam.Init(hardwareMap);

        waitForStart();

        while (this.opModeIsActive()) {
            sleep(100);

            webcam.Update();

            List<AprilTagDetection> tags = webcam.GetDetectedTags();

            for (AprilTagDetection tag : tags) {
                telemetry.addData("tag: ", tag.id);
                telemetry.update();
            }

        }
    }
}
