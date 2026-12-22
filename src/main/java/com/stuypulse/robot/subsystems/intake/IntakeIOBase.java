/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeMotorConfig;
import com.stuypulse.robot.util.spark.logged.LoggedSparkFlex;

public class IntakeIOBase implements IntakeIO {
    private LoggedSparkFlex topOrangeRoller;
    private LoggedSparkFlex bottomOrangeRoller;
    private LoggedSparkFlex sushiRoller;

    public IntakeIOBase(LoggedSparkFlex topOrangeRoller, LoggedSparkFlex bottomOrangeRoller, LoggedSparkFlex sushiRoller) {
        this.topOrangeRoller = bottomOrangeRoller;
        this.bottomOrangeRoller = bottomOrangeRoller;
        this.sushiRoller = sushiRoller;

        topOrangeRoller.configure(IntakeMotorConfig.motorConfig);
        bottomOrangeRoller.configure(IntakeMotorConfig.motorConfig);
        sushiRoller.configure(IntakeMotorConfig.motorConfig);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        topOrangeRoller.updateInputs(inputs.topOrangeRoller);
        bottomOrangeRoller.updateInputs(inputs.bottomOrangeRoller);
        sushiRoller.updateInputs(inputs.sushiRoller);
    }

    @Override
    public void applyOutputs(IntakeIOOutputs outputs) {
        switch (outputs.outputMode) {
            case STOP -> {
                topOrangeRoller.stopMotor();
                bottomOrangeRoller.stopMotor();
                sushiRoller.stopMotor();
            }
            case VOLTAGE -> {
                topOrangeRoller.setVoltage(outputs.topOrangeRollerVoltage);
                bottomOrangeRoller.setVoltage(outputs.bottomOrangeRollerVoltage);
                if (outputs.shouldRunSushiRoller) {
                    sushiRoller.setVoltage(outputs.sushiRollerVoltage);
                } else {
                    sushiRoller.stopMotor();
                }
            }
        }
    }
}
