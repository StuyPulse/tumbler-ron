/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.spark.sim;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/**
 *
 *
 * <h2>System Simulation</h2>
 *
 * <p>This interface defines the contract for a system simulation, which can be used to abstract the
 * behavior of all WPILib linear system sims in one interface.
 */
public interface SystemSim<T> {
    /**
     * Sets the input voltage for the simulation.
     *
     * @param voltage The input voltage, in volts, to set for the simulation.
     */
    void setInputVoltage(double volts);

    /**
     * Sets the input voltage for the simulation.
     *
     * @param voltage The input voltage to set for the simulation.
     */
    default void setInputVoltage(Voltage voltage) {
        setInputVoltage(voltage.in(Volts));
    }

    /**
     * Updates the simulation
     *
     * @param dt The time step, in seconds, to advance the simulation
     */
    void update(double dtSeconds);

    /**
     * Updates the simulation
     *
     * @param dt The time step to advance the simulation
     */
    default void update(Time dt) {
        update(dt.in(Seconds));
    }

    /**
     * Gets the current position of the mechanism in the simulation.
     *
     * @return The current position of the mechanism.
     */
    Angle getMechanismPosition();

    /**
     * Gets the current velocity of the mechanism in the simulation.
     *
     * @return The current velocity of the mechanism.
     */
    AngularVelocity getMechanismVelocity();

    /**
     * Gets the wrapped WPILib linear system simulation instance.
     *
     * @return The wrapped WPILib linear system simulation instance.
     */
    T getLinearSystemSim();

    static SystemSim<DCMotorSim> of(DCMotorSim dcMotorSim) {
        return new SystemSim<DCMotorSim>() {
            @Override
            public void setInputVoltage(double volts) {
                dcMotorSim.setInputVoltage(volts);
            }

            @Override
            public void update(double dtSeconds) {
                dcMotorSim.update(dtSeconds);
            }

            @Override
            public Angle getMechanismPosition() {
                return dcMotorSim.getAngularPosition();
            }

            @Override
            public AngularVelocity getMechanismVelocity() {
                return dcMotorSim.getAngularVelocity();
            }

            @Override
            public DCMotorSim getLinearSystemSim() {
                return dcMotorSim;
            }
        };
    }

    static SystemSim<FlywheelSim> of(FlywheelSim flywheelSim) {
        return new SystemSim<FlywheelSim>() {
            private Angle position = Rotations.zero();
            private final MutTime deltaTime = Seconds.mutable(0);

            @Override
            public void setInputVoltage(double volts) {
                flywheelSim.setInputVoltage(volts);
            }

            @Override
            public void update(double dtSeconds) {
                deltaTime.mut_setMagnitude(dtSeconds);
                flywheelSim.update(dtSeconds);
                position = position.plus(flywheelSim.getAngularVelocity().times(deltaTime));
            }

            @Override
            public Angle getMechanismPosition() {
                return position;
            }

            @Override
            public AngularVelocity getMechanismVelocity() {
                return flywheelSim.getAngularVelocity();
            }

            @Override
            public FlywheelSim getLinearSystemSim() {
                return flywheelSim;
            }
        };
    }

    static SystemSim<SingleJointedArmSim> of(SingleJointedArmSim armSim) {
        return new SystemSim<SingleJointedArmSim>() {
            @Override
            public void setInputVoltage(double volts) {
                armSim.setInputVoltage(volts);
            }

            @Override
            public void update(double dtSeconds) {
                armSim.update(dtSeconds);
            }

            @Override
            public Angle getMechanismPosition() {
                return Radians.of(armSim.getAngleRads());
            }

            @Override
            public AngularVelocity getMechanismVelocity() {
                return RadiansPerSecond.of(armSim.getVelocityRadPerSec());
            }

            @Override
            public SingleJointedArmSim getLinearSystemSim() {
                return armSim;
            }
        };
    }

    static SystemSim<ElevatorSim> of(ElevatorSim elevatorSim, Distance drumRadius) {
        return new SystemSim<ElevatorSim>() {
            @Override
            public void setInputVoltage(double volts) {
                elevatorSim.setInputVoltage(volts);
            }

            @Override
            public void update(double dtSeconds) {
                elevatorSim.update(dtSeconds);
            }

            @Override
            public Angle getMechanismPosition() {
                return Radians.of(elevatorSim.getPositionMeters() / drumRadius.in(Meters));
            }

            @Override
            public AngularVelocity getMechanismVelocity() {
                return RadiansPerSecond.of(
                        elevatorSim.getVelocityMetersPerSecond() / drumRadius.in(Meters));
            }

            @Override
            public ElevatorSim getLinearSystemSim() {
                return elevatorSim;
            }
        };
    }
}
