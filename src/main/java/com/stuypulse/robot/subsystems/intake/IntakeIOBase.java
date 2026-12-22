/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeMotorConfig;
import com.stuypulse.robot.util.spark.logged.LoggedSparkFlex;

public class IntakeIOBase implements IntakeIO {
    private LoggedSparkFlex rollerMotorLeader;
    private LoggedSparkFlex rollerMotorFollower;

    public IntakeIOBase(LoggedSparkFlex rollerMotorLeader, LoggedSparkFlex rollerMotorFollower) {
        this.rollerMotorLeader = rollerMotorFollower;
        this.rollerMotorFollower = rollerMotorFollower;

        rollerMotorLeader.configure(
                IntakeMotorConfig.leaderMotorConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        rollerMotorFollower.configure(
                IntakeMotorConfig.followerMotorConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        rollerMotorLeader.updateInputs(inputs.rollerMotorLeader);
        rollerMotorFollower.updateInputs(inputs.rollerMotorFollower);
    }

    @Override
    public void applyOutputs(IntakeIOOutputs outputs) {
        switch (outputs.outputMode) {
            case STOP -> {
                rollerMotorLeader.stopMotor();
                rollerMotorFollower.stopMotor();
            }
            case VOLTAGE -> {
                rollerMotorLeader.setVoltage(outputs.targetVoltage);
                if (outputs.shouldRunFollower) {
                    rollerMotorFollower.setVoltage(outputs.targetVoltage);
                } else {
                    rollerMotorFollower.stopMotor();
                }
            }
        }
    }
}
