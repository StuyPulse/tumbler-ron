/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Volts;

import com.stuypulse.robot.util.spark.logged.SparkFlexInputs;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface IntakeIO {
    @AutoLog
    public class IntakeIOInputs {
        public SparkFlexInputs topOrangeRoller = new SparkFlexInputs();
        public SparkFlexInputs bottomOrangeRoller = new SparkFlexInputs();
        public SparkFlexInputs sushiRoller = new SparkFlexInputs();
    }

    public enum IntakeIOOutputMode {
        STOP,
        VOLTAGE
    }

    public class IntakeIOOutputs {
        @AutoLogOutput(key = "Intake/Output Mode")
        public IntakeIOOutputMode outputMode = IntakeIOOutputMode.STOP;

        @AutoLogOutput(key = "Intake/Top Orange Roller Target Voltage")
        public Voltage topOrangeRollerVoltage = Volts.zero();

        @AutoLogOutput(key = "Intake/Bottom Orange Roller Target Voltage")
        public Voltage bottomOrangeRollerVoltage = Volts.zero();

        @AutoLogOutput(key = "Intake/Sushi Roller Target Voltage")
        public Voltage sushiRollerVoltage = Volts.zero();

        @AutoLogOutput(key = "Intake/Should Run Sushi Roller")
        public boolean shouldRunSushiRoller = false;
    }

    public default void updateInputs(IntakeIOInputs inputs) {}

    public default void applyOutputs(IntakeIOOutputs outputs) {}
}
