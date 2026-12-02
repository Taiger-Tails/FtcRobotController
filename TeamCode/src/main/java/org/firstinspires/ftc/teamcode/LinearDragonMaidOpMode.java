package org.firstinspires.ftc.teamcode;

import android.os.Build;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;

public abstract class LinearDragonMaidOpMode extends LinearOpMode {
    public void InitializeRobotComponents() {
        Class<?> c = this.getClass();

        for (Field field : c.getFields()) {
            Class<?> superclass = field.getType().getSuperclass();

            telemetry.addLine(field.getType().getName());

            if (superclass != null && superclass.getSimpleName().equals("RobotComponent")) {
                try {
                    RobotComponent component = ((RobotComponent) field.get(this));

                    component.Init(hardwareMap);

                } catch (
                        IllegalAccessException e) {
                    throw new RuntimeException(e);
                }
            }
        }
    }
}
