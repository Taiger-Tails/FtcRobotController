package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Datatypes.Coordinate2d;
import org.firstinspires.ftc.teamcode.Datatypes.Vector2d;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class TestAutonomous extends DragonMaidAutonomous {
    @Override
    public void runOpMode() {
        Init(hardwareMap);
        waitForStart();

        while (true) {
            DriveToCoordinate(
                    new Coordinate2d(new Vector2d(0, INCHES_PER_SQUARE), Drive.Imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS))
            );

            DriveToCoordinate(
                    new Coordinate2d(new Vector2d(0, 0), Drive.Imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS))
            );
        }
    }
}
