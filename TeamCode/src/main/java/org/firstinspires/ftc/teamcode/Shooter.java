package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class Shooter extends RobotComponent {
    // Make variables

    public DcMotorEx ShooterMotor, ShooterMotor2;
    private CRServo ServoLeft, ServoRight;

    final public Constants Constants = new Constants();
    final public double MAX_SHOOTER_POWER = 0.8;

    private double PreviousMotorRevs = 0;
    public double ShooterSpeed = 0;
    public double MaxShooterPower = MAX_SHOOTER_POWER;
    final public double MIN_SPEED_TO_ENABLE_SERVOS = 0.008;
    final public String SERVO_RIGHT_NAME = "SR";
    final public String SERVO_LEFT_NAME = "SL";
    final public String SHOOTER_WHEEL_NAME = "Shooter";
    final public String SECOND_SHOOTER_WHEEL_NAME = "Shooter2";

    public void Init(HardwareMap HwMap) {
        // Set variables
        PIDFCoefficients PIDFCoefficients = new PIDFCoefficients(15, 1.0102, 12, 0);

        ShooterMotor = HwMap.get(DcMotorEx.class, SHOOTER_WHEEL_NAME);
        ServoLeft = HwMap.get(CRServo.class, SERVO_LEFT_NAME);
        ServoRight = HwMap.get(CRServo.class, SERVO_RIGHT_NAME);
        ShooterMotor2 = HwMap.get(DcMotorEx.class, SECOND_SHOOTER_WHEEL_NAME);

        ShooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);

        ShooterMotor2.setPIDFCoefficients(Constants.WHEEL_RUN_MODE, PIDFCoefficients);
        ShooterMotor.setPIDFCoefficients(Constants.WHEEL_RUN_MODE, PIDFCoefficients);

        // Set it to break because when testing it wastes time by not coming to a complete stop
        ShooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void SetShooterPower(final double Power) {
        final double motorRevs = ShooterMotor.getCurrentPosition() / ShooterMotor.getMotorType().getTicksPerRev();

        ShooterMotor.setPower(Power * MaxShooterPower);
        ShooterMotor2.setPower(Power * MaxShooterPower);
        ShooterSpeed = motorRevs - PreviousMotorRevs;
        PreviousMotorRevs = motorRevs;
    }

    public void SetServoPower(final double Power) {
        if (Math.abs(ShooterSpeed) > MIN_SPEED_TO_ENABLE_SERVOS - (MAX_SHOOTER_POWER - MaxShooterPower / 1000)) {
            ServoLeft.setPower(-Power);
            ServoRight.setPower(Power);
        } else {
            ServoLeft.setPower(0);
            ServoRight.setPower(0);
        }
    }
}
