package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.Datatypes.Coordinate2d;
import org.firstinspires.ftc.teamcode.Datatypes.Vector2d;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class CloseAutonomous extends DragonMaidAutonomous {

    public void runOpMode() {
        InitializeRobotComponents();
        waitForStart();

        DriveToCoordinate(new Coordinate2d(new Vector2d(0, -INCHES_PER_SQUARE * 2), 0));

        sleep(100);

        SetShooterPower(1);

        sleep(3000);

        for (double i = 1; i <= 3; i++) {
            SetServoPower(1);

            sleep(500);

            SetServoPower(0);

            sleep(1500);
        }

        SetShooterPower(0);

        sleep(100);

        DriveToCoordinate(new Coordinate2d(new Vector2d(INCHES_PER_SQUARE, -INCHES_PER_SQUARE * 3), 0));
    }
}
