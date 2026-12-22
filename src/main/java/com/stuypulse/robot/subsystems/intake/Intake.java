/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeSettings;
import com.stuypulse.robot.subsystems.intake.IntakeIO.IntakeIOOutputMode;
import com.stuypulse.robot.subsystems.intake.IntakeIO.IntakeIOOutputs;
import com.stuypulse.robot.util.PeriodicSubsystem;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;

import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Intake extends PeriodicSubsystem {
    private IntakeIO io;
    private IntakeIOInputsAutoLogged inputs;
    private IntakeIOOutputs outputs;

    @AutoLogOutput(key = "Intake/State")
    private IntakeState state;

    public enum IntakeState {
        STOP,
        INTAKE,
        OUTTAKE
    }

    public Intake(IntakeIO io) {
        this.io = io;
        this.inputs = new IntakeIOInputsAutoLogged();
        this.outputs = new IntakeIOOutputs();
        this.state = IntakeState.STOP;
    }

    private void setState(IntakeState state) {
        this.state = state;
    }

    public IntakeState getState() {
        return state;
    }

    private void runIntakeStop() {
        outputs.outputMode = IntakeIOOutputMode.STOP;
    }

    private void runIntakeVoltage(Voltage topOrangeRollerVoltage, Voltage bottomOrangeRollerVoltage, Voltage sushiRollerVoltage, boolean shouldRunSushiRoller) {
        outputs.outputMode = IntakeIOOutputMode.VOLTAGE;
        outputs.topOrangeRollerVoltage = topOrangeRollerVoltage;
        outputs.bottomOrangeRollerVoltage = bottomOrangeRollerVoltage;
        outputs.sushiRollerVoltage = sushiRollerVoltage;
        outputs.shouldRunSushiRoller = shouldRunSushiRoller;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        if (!GlobalSettings.EnabledSubsystems.INTAKE.get()) {
            runIntakeStop();
            return;
        }
        switch (state) {
            case STOP -> runIntakeStop();
            case INTAKE -> runIntakeVoltage(
                IntakeSettings.INTAKE_VOLTAGE,
                IntakeSettings.INTAKE_VOLTAGE,
                IntakeSettings.INTAKE_VOLTAGE.unaryMinus(),
                true
            );
            case OUTTAKE -> runIntakeVoltage(
                IntakeSettings.INTAKE_VOLTAGE.unaryMinus(),
                IntakeSettings.INTAKE_VOLTAGE.unaryMinus(),
                Volts.zero(),
                false
            );
        }
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }

    public Command commandIntakeState(IntakeState state) {
        return run(() -> setState(state)).withName("Set " + getName() + " state to " + state);
    }
}
