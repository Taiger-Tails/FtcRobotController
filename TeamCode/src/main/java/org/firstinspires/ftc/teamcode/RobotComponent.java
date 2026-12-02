package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.lang.annotation.Annotation;

@interface DragonMaid_Disabled {}

public abstract class RobotComponent {
    abstract void Init(HardwareMap hw);
    boolean IsDisabled() {
        Class<?> c = this.getClass();

        for (Annotation declaredAnnotation : c.getDeclaredAnnotations()) {
            if (declaredAnnotation.toString().equals("DragonMaid_Disabled"))
                return true;
        }

        return false;
    }
}