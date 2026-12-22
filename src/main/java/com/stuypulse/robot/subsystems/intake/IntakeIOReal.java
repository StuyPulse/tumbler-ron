/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeDeviceIds;
import com.stuypulse.robot.util.spark.logged.LoggedSparkFlex;

public class IntakeIOReal extends IntakeIOBase {
    public IntakeIOReal() {
        super(
                new LoggedSparkFlex(IntakeDeviceIds.TOP_ORANGE_ROLLER_MOTOR, MotorType.kBrushless),
                new LoggedSparkFlex(IntakeDeviceIds.BOTTOM_ORANGE_ROLLER_MOTOR, MotorType.kBrushless),
                new LoggedSparkFlex(IntakeDeviceIds.SUSHI_ROLLER_MOTOR, MotorType.kBrushless)
        );
    }
}
