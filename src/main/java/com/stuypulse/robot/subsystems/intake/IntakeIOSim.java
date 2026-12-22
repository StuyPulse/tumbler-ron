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
    private static final SystemSim<FlywheelSim> leaderSim =
            SystemSim.of(
                    new FlywheelSim(
                            LinearSystemId.createFlywheelSystem(
                                    DCMotor.getNeoVortex(1),
                                    IntakeSimulation.MOI.in(KilogramSquareMeters),
                                    IntakeSimulation.GEAR_RATIO),
                            DCMotor.getNeoVortex(1)));
    private SparkFlexSimulation rollerMotorLeader;

    private static final SystemSim<FlywheelSim> followerSim =
            SystemSim.of(
                    new FlywheelSim(
                            LinearSystemId.createFlywheelSystem(
                                    DCMotor.getNeoVortex(1),
                                    IntakeSimulation.MOI.in(KilogramSquareMeters),
                                    IntakeSimulation.GEAR_RATIO),
                            DCMotor.getNeoVortex(1)));
    private SparkFlexSimulation rollerMotorFollower;

    private static SparkFlexSimulation getRollerMotorLeader() {
        return new SparkFlexSimulation(
                IntakeDeviceIds.LEADER_MOTOR,
                MotorType.kBrushless,
                DCMotor.getNeoVortex(1),
                leaderSim);
    }

    private static SparkFlexSimulation getRollerMotorFollower() {
        return new SparkFlexSimulation(
                IntakeDeviceIds.FOLLOWER_MOTOR,
                MotorType.kBrushless,
                DCMotor.getNeoVortex(1),
                followerSim);
    }

    private IntakeIOSim(SparkFlexSimulation leaderMotor, SparkFlexSimulation followerMotor) {
        super(leaderMotor, followerMotor);
        this.rollerMotorLeader = leaderMotor;
        this.rollerMotorFollower = followerMotor;
    }

    public IntakeIOSim() {
        this(getRollerMotorLeader(), getRollerMotorFollower());
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        leaderSim.update(GlobalSettings.DT);
        rollerMotorLeader.advance();

        followerSim.update(GlobalSettings.DT);
        rollerMotorFollower.advance();

        super.updateInputs(inputs);
    }
}
