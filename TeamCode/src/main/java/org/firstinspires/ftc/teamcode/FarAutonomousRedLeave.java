package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Datatypes.Coordinate2d;
import org.firstinspires.ftc.teamcode.Datatypes.Vector2d;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class FarAutonomousRedLeave extends DragonMaidAutonomous {
    @Override
    public void runOpMode() {
        Init(hardwareMap);

        waitForStart();

        DriveToCoordinate(new Coordinate2d(new Vector2d(0, -INCHES_PER_SQUARE * 1.25), 0));
    }
}
