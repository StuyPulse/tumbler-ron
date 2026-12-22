/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.spark.sim;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.sim.SparkFlexSim;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkSim;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.util.spark.logged.LoggedSparkFlex;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotController;
import java.util.HashMap;

public class SparkFlexSimulation extends LoggedSparkFlex {
    private static final Temperature ROOM_TEMP = Celsius.of(25.0);
    private static final Energy THERMAL_CAPACITANCE = Joules.of(180.0); // Joules per degree celsius
    private static final Temperature THERMAL_RESISTANCE =
            Celsius.of(1.8); // Degree celsius per watt

    private static HashMap<Integer, SparkFlexSimulation> deviceIdToMotor = new HashMap<>();

    private final SystemSim<?> simAdapter;
    private final SparkSim sparkSim;

    private final Resistance WINDING_RESISTANCE;
    private double simTempC;

    public SparkFlexSimulation(SparkFlex sparkFlex, DCMotor motor, SystemSim<?> adapter) {
        super(sparkFlex.getDeviceId(), sparkFlex.getMotorType());
        this.simAdapter = adapter;

        this.WINDING_RESISTANCE = Ohms.of(motor.rOhms);
        this.simTempC = ROOM_TEMP.in(Celsius);

        super.temperature = () -> Celsius.of(simTempC);

        this.sparkSim = new SparkFlexSim(sparkFlex, motor);

        deviceIdToMotor.put(sparkFlex.getDeviceId(), this);
    }

    public SparkFlexSimulation(
            int deviceId, MotorType motorType, DCMotor motor, SystemSim<?> adapter) {
        this(new SparkFlex(deviceId, motorType), motor, adapter);
    }

    private void setSimulatedTemperature() {
        double currentDrawAmps = sparkSim.getMotorCurrent();

        double heatGeneratedWatts = Math.pow(currentDrawAmps, 2) * WINDING_RESISTANCE.in(Ohms);
        double heatDissipatedWatts =
                (simTempC - ROOM_TEMP.in(Celsius)) / THERMAL_RESISTANCE.in(Celsius);

        double netPowerWatts = heatGeneratedWatts - heatDissipatedWatts;
        simTempC +=
                (netPowerWatts / THERMAL_CAPACITANCE.in(Joules)) * GlobalSettings.DT.in(Seconds);
    }

    /**
     * Advances the simulation state of the motor. This should be called only AFTER updating the
     * corresponding SystemSim.
     */
    public void advance() {
        if (isFollower()) {
            SparkFlexSimulation leaderMotor =
                    deviceIdToMotor.get(configAccessor.getFollowerModeLeaderId());
            if (leaderMotor != null) {
                sparkSim.setAppliedOutput(leaderMotor.getAppliedOutput());
            }
        }

        double batteryVoltage = RobotController.getBatteryVoltage();
        double DT = GlobalSettings.DT.in(Seconds);

        simAdapter.setInputVoltage(getAppliedOutput() * batteryVoltage);
        simAdapter.update(DT);
        sparkSim.iterate(simAdapter.getMechanismVelocity().in(RPM), batteryVoltage, DT);
        setSimulatedTemperature();
    }
}
