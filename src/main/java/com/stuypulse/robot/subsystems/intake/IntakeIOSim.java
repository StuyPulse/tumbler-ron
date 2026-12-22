/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeDeviceIds;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeSimulation;
import com.stuypulse.robot.util.spark.sim.SparkFlexSimulation;
import com.stuypulse.robot.util.spark.sim.SystemSim;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class IntakeIOSim extends IntakeIOBase {
    private static final SystemSim<FlywheelSim> topOrangeRollerSim =
            SystemSim.of(
                    new FlywheelSim(
                            LinearSystemId.createFlywheelSystem(
                                    DCMotor.getNeoVortex(1),
                                    IntakeSimulation.MOI.in(KilogramSquareMeters),
                                    IntakeSimulation.GEAR_RATIO),
                            DCMotor.getNeoVortex(1)));
    private SparkFlexSimulation topOrangeRollerMotor;

    private static final SystemSim<FlywheelSim> bottomOrangeRollerSim =
            SystemSim.of(
                    new FlywheelSim(
                            LinearSystemId.createFlywheelSystem(
                                    DCMotor.getNeoVortex(1),
                                    IntakeSimulation.MOI.in(KilogramSquareMeters),
                                    IntakeSimulation.GEAR_RATIO),
                            DCMotor.getNeoVortex(1)));
    private SparkFlexSimulation bottomOrangeRollerMotor;

    private static final SystemSim<FlywheelSim> sushiRollerSim =
            SystemSim.of(
                    new FlywheelSim(
                            LinearSystemId.createFlywheelSystem(
                                    DCMotor.getNeoVortex(1),
                                    IntakeSimulation.MOI.in(KilogramSquareMeters),
                                    IntakeSimulation.GEAR_RATIO),
                            DCMotor.getNeoVortex(1)));
    private SparkFlexSimulation sushiRollerMotor;

    private static SparkFlexSimulation getTopOrangeRollerMotor() {
        return new SparkFlexSimulation(
                IntakeDeviceIds.TOP_ORANGE_ROLLER_MOTOR,
                MotorType.kBrushless,
                DCMotor.getNeoVortex(1),
                topOrangeRollerSim);
    }

    private static SparkFlexSimulation getBottomOrangeRollerMotor() {
        return new SparkFlexSimulation(
                IntakeDeviceIds.BOTTOM_ORANGE_ROLLER_MOTOR,
                MotorType.kBrushless,
                DCMotor.getNeoVortex(1),
                bottomOrangeRollerSim);
    }

    private static SparkFlexSimulation getSushiRollerMotor() {
        return new SparkFlexSimulation(
                IntakeDeviceIds.SUSHI_ROLLER_MOTOR,
                MotorType.kBrushless,
                DCMotor.getNeoVortex(1),
                sushiRollerSim
        );
    }

    private IntakeIOSim(SparkFlexSimulation topOrange, SparkFlexSimulation bottomOrange, SparkFlexSimulation sushi) {
        super(topOrange, bottomOrange, sushi);
        this.topOrangeRollerMotor = topOrange;
        this.bottomOrangeRollerMotor = bottomOrange;
        this.sushiRollerMotor = sushi;
    }

    public IntakeIOSim() {
        this(getTopOrangeRollerMotor(), getBottomOrangeRollerMotor(), getSushiRollerMotor());
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        topOrangeRollerSim.update(GlobalSettings.DT);
        topOrangeRollerMotor.advance();

        bottomOrangeRollerSim.update(GlobalSettings.DT);
        bottomOrangeRollerMotor.advance();

        sushiRollerSim.update(GlobalSettings.DT);
        sushiRollerMotor.advance();

        super.updateInputs(inputs);
    }
}
