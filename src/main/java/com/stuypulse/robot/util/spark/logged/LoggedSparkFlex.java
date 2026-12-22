/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.spark.logged;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkBaseConfig;

import com.revrobotics.ResetMode;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.*;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class LoggedSparkFlex extends SparkFlex {
    public static final Time DEFAULT_MOTOR_CONNECTED_DEBOUNCE = Seconds.of(0.5);

    private final Debouncer motorConnectedDebouncer;

    protected BooleanSupplier connected;
    protected Supplier<Current> statorCurrent;
    protected Supplier<Current> supplyCurrent;
    protected Supplier<Temperature> temperature;
    protected Supplier<Voltage> appliedVoltage;
    protected Supplier<Angle> position;
    protected Supplier<AngularVelocity> velocity;

    public LoggedSparkFlex(int deviceId, MotorType motorType, double connectedDebounceTimeSeconds) {
        super(deviceId, motorType);

        this.motorConnectedDebouncer = new Debouncer(connectedDebounceTimeSeconds);
        this.connected = () -> motorConnectedDebouncer.calculate(getLastError() == REVLibError.kOk);
        this.statorCurrent = () -> Amps.of(this.getOutputCurrent());
        this.supplyCurrent = () -> statorCurrent.get().times(Math.abs(getAppliedOutput()));
        this.temperature = () -> Celsius.of(getMotorTemperature());
        this.appliedVoltage = () -> Volts.of(getBusVoltage() * getAppliedOutput());
        this.position = () -> Rotations.of(getEncoder().getPosition());
        this.velocity = () -> RPM.of(getEncoder().getVelocity());
    }

    public LoggedSparkFlex(int deviceId, MotorType motorType, Time connectedDebounceTime) {
        this(deviceId, motorType, connectedDebounceTime.in(Seconds));
    }

    public LoggedSparkFlex(int deviceId, MotorType motorType) {
        this(deviceId, motorType, DEFAULT_MOTOR_CONNECTED_DEBOUNCE);
    }

    public void updateInputs(SparkFlexInputs inputs) {
        inputs.connected =
                motorConnectedDebouncer.calculate(this.getLastError() == REVLibError.kOk);

        inputs.connected = connected.getAsBoolean();
        inputs.statorCurrent = statorCurrent.get();
        inputs.supplyCurrent = supplyCurrent.get();
        inputs.temperature = temperature.get();
        inputs.appliedVoltage = appliedVoltage.get();
        inputs.position = position.get();
        inputs.velocity = velocity.get();
    }

    public void configure(SparkBaseConfig config) {
        this.configure(config, com.revrobotics.ResetMode.kResetSafeParameters, com.revrobotics.PersistMode.kPersistParameters);
    }

    public boolean isConnected() {
        return connected.getAsBoolean();
    }

    public Current getStatorCurrent() {
        return statorCurrent.get();
    }

    public Current getSupplyCurrent() {
        return supplyCurrent.get();
    }

    public Temperature getTemperature() {
        return temperature.get();
    }

    public Voltage getAppliedVoltage() {
        return appliedVoltage.get();
    }

    public Angle getPosition() {
        return position.get();
    }

    public AngularVelocity getVelocity() {
        return velocity.get();
    }
}
