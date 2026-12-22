/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.spark.logged;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class SparkFlexInputs implements LoggableInputs, Cloneable {
    public boolean connected = false;
    public Current supplyCurrent = Amps.zero();
    public Current statorCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
    public Angle position = Degrees.zero();
    public Voltage appliedVoltage = Volts.zero();
    public AngularVelocity velocity = DegreesPerSecond.zero();

    @Override
    public void toLog(LogTable table) {
        table.put("Connected", connected);
        table.put("SupplyCurrent", supplyCurrent);
        table.put("StatorCurrent", statorCurrent);
        table.put("Temperature", temperature);
        table.put("Position", position);
        table.put("AppliedVoltage", appliedVoltage);
        table.put("Velocity", velocity);
    }

    @Override
    public void fromLog(LogTable table) {
        connected = table.get("Connected", connected);
        supplyCurrent = table.get("SupplyCurrent", supplyCurrent);
        statorCurrent = table.get("StatorCurrent", statorCurrent);
        temperature = table.get("Temperature", temperature);
        position = table.get("Position", position);
        appliedVoltage = table.get("AppliedVoltage", appliedVoltage);
        velocity = table.get("Velocity", velocity);
    }

    public SparkFlexInputs clone() {
        SparkFlexInputs copy = new SparkFlexInputs();
        copy.connected = connected;
        copy.supplyCurrent = this.supplyCurrent;
        copy.statorCurrent = this.statorCurrent;
        copy.temperature = this.temperature;
        copy.position = this.position;
        copy.appliedVoltage = this.appliedVoltage;
        copy.velocity = this.velocity;
        return copy;
    }
}
