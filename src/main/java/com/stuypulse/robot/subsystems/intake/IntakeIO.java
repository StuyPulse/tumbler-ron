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
        public SparkFlexInputs rollerMotorLeader = new SparkFlexInputs();
        public SparkFlexInputs rollerMotorFollower = new SparkFlexInputs();
    }

    public enum IntakeIOOutputMode {
        STOP,
        VOLTAGE
    }

    public class IntakeIOOutputs {
        @AutoLogOutput(key = "Intake/Output Mode")
        public IntakeIOOutputMode outputMode = IntakeIOOutputMode.STOP;

        @AutoLogOutput(key = "Intake/Target Voltage")
        public Voltage targetVoltage = Volts.zero();

        @AutoLogOutput(key = "Intake/Should Run Follower")
        public boolean shouldRunFollower = false;
    }

    public default void updateInputs(IntakeIOInputs inputs) {}

    public default void applyOutputs(IntakeIOOutputs outputs) {}
}
