package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Datatypes.Coordinate2d;
import org.firstinspires.ftc.teamcode.Datatypes.Vector2d;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class FarAutonomousRed extends DragonMaidAutonomous {

    @Override
    public void runOpMode() {
        Init(hardwareMap);

        MAX_SHOOTER_POWER = 0.9;

        waitForStart();

        SetShooterPower(1);

        Rotate(-1);

        sleep(175);

        Rotate(0);

        sleep(2500);

        for (double i = 1; i <= 3; i++) {
            SetServoPower(1);

            sleep(500);

            SetServoPower(0);

            sleep(1500);
        }

        SetShooterPower(0);

        sleep(100);

        DriveToCoordinate(new Coordinate2d(new Vector2d(0, -INCHES_PER_SQUARE), 0));
    }
}
