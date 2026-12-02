package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Datatypes.Coordinate2d;

@TeleOp
public class Main extends DragonMaidAutonomous {
    // Make variables
    boolean DriveSlowness, ServoWait = false;

    Coordinate2d Coordinate = new Coordinate2d();

    @Override
    public void runOpMode() throws InterruptedException {
        InitializeRobotComponents();

        waitForStart();

        while (this.opModeIsActive()) {
            sleep(1);
            if (ServoWait && this.getRuntime() % 1000 == 0) {
                //Shooter.SetServoPower(0);
                ServoWait = false;
            }

            final double ServoSpinDirection = gamepad1.left_trigger - gamepad1.right_trigger;

            DriveSlowness = gamepad1.left_stick_button || gamepad1.right_stick_button || gamepad1.right_bumper || gamepad1.left_bumper;

            telemetry.addData("Drive Slowness", DriveSlowness);
            //telemetry.addData("Current Max Shooter Power", Shooter.MaxShooterPower);
            telemetry.addData("Yaw", Drive.Imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.update();

            final double Aqua = DriveSlowness ? 0.15 : 1; // Aqua is useful!

            Coordinate.Position.x += gamepad1.left_stick_x * Aqua;
            Coordinate.Position.z += gamepad1.left_stick_y * Aqua;
            Coordinate.Rotation += gamepad1.right_stick_x * Aqua;

            DriveToCoordinate(Coordinate);

//            Shooter.SetShooterPower(gamepad1.a ? 1 : gamepad1.b ? -1 : 0);
//            Shooter.SetServoPower(ServoSpinDirection > 0 ? 0.8 : ServoSpinDirection < 0 ? -0.8 : 0);
//
//            if (gamepad1.dpadDownWasReleased())
//                Shooter.MaxShooterPower = Math.max(Shooter.MaxShooterPower - 0.1, 0);
//            else if (gamepad1.dpadUpWasReleased())
//                Shooter.MaxShooterPower = Math.min(Shooter.MaxShooterPower + 0.1, 1);
//
//            if (gamepad1.xWasPressed()) {
//                ServoWait = true;
//                Shooter.SetServoPower(0.8);
//            }

            if (gamepad1.shareWasPressed()) Drive.ResetIMU();
        }
    }

}
