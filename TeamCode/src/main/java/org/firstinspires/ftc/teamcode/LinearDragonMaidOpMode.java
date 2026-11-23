package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.lang.reflect.Field;

public abstract class LinearDragonMaidOpMode extends LinearOpMode {
    public void InitializeRobotComponents() {
        Class<?> c = this.getClass();

        for (Field field : c.getFields()) {
            telemetry.addLine("test2");
            if (field.getType() == RobotComponent.class) {
                telemetry.addLine("test1");
                try {
                    RobotComponent robotComponent = ((RobotComponent)field.get(c));

                    assert robotComponent != null;

                    robotComponent.Init(hardwareMap);
                } catch (IllegalAccessException e) {
                    telemetry.addData("failed to run init ;-; ", e.getMessage());
                }
            }
        }
    }
}
