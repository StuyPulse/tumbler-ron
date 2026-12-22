/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot;

import com.stuypulse.robot.commands.auton.Auton;
import com.stuypulse.robot.commands.auton.AutonFactory;
import com.stuypulse.robot.constants.DriverConstants;
import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.intake.Intake;
import com.stuypulse.robot.subsystems.intake.Intake.IntakeState;
import com.stuypulse.robot.subsystems.intake.IntakeIO;
import com.stuypulse.robot.subsystems.intake.IntakeIOReal;
import com.stuypulse.robot.subsystems.intake.IntakeIOSim;
import com.stuypulse.robot.subsystems.swerve.GyroIO;
import com.stuypulse.robot.subsystems.swerve.GyroIOReal;
import com.stuypulse.robot.subsystems.swerve.ModuleIOReal;
import com.stuypulse.robot.subsystems.swerve.ModuleIOSim;
import com.stuypulse.robot.subsystems.swerve.Swerve;
import com.stuypulse.robot.subsystems.swerve.TunerConstants;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import java.util.function.Consumer;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 *
 *
 * <h2>Robot Container Class</h2>
 *
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

    // Gamepads
    public final CommandXboxController driver =
            new CommandXboxController(DriverConstants.Driver.DRIVER_INDEX);

    // Subsystem
    private final Swerve swerve;
    private final Intake intake;

    // Autons
    private final LoggedDashboardChooser<Auton> autonChooser =
            new LoggedDashboardChooser<>("Auton");

    // Robot container

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        switch (GlobalSettings.CURRENT_MODE) {
            case REAL -> {
                swerve =
                        new Swerve(
                                new GyroIOReal(),
                                new ModuleIOReal(TunerConstants.FrontLeft),
                                new ModuleIOReal(TunerConstants.FrontRight),
                                new ModuleIOReal(TunerConstants.BackLeft),
                                new ModuleIOReal(TunerConstants.BackRight));
                intake = new Intake(new IntakeIOReal());
            }
            case SIM -> {
                swerve =
                        new Swerve(
                                new GyroIO() {},
                                new ModuleIOSim(TunerConstants.FrontLeft),
                                new ModuleIOSim(TunerConstants.FrontRight),
                                new ModuleIOSim(TunerConstants.BackLeft),
                                new ModuleIOSim(TunerConstants.BackRight));
                intake = new Intake(new IntakeIOSim());
            }
            default -> {
                swerve =
                        new Swerve(
                                new GyroIOReal(),
                                new ModuleIOReal(TunerConstants.FrontLeft),
                                new ModuleIOReal(TunerConstants.FrontRight),
                                new ModuleIOReal(TunerConstants.BackLeft),
                                new ModuleIOReal(TunerConstants.BackRight));
                intake = new Intake(new IntakeIO() {});
            }
        }

        configureDefaultCommands();
        configureButtonBindings();
        configureAutons();
        SmartDashboard.putData("Field", FieldConstants.FIELD_2D);

        // COMMENT OUT BEFORE MATCHES
        configureSysID();
    }

    /** ************ */
    /** DEFAULTS ** */
    /** ************ */
    private void configureDefaultCommands() {
        swerve.setDefaultCommand(swerve.joystickDrive(driver));
        intake.setDefaultCommand(intake.commandIntakeState(IntakeState.STOP));
    }

    /***************/
    /*** BUTTONS ***/
    /***************/

    /** This method is used to configure button bindings for controlling the robot. */
    private void configureButtonBindings() {
        driver.povUp().onTrue(Commands.runOnce(() -> swerve.resetHeading(Rotation2d.kZero)));

        driver.leftTrigger().toggleOnTrue(intake.commandIntakeState(IntakeState.INTAKE));
        driver.rightTrigger().toggleOnTrue(intake.commandIntakeState(IntakeState.OUTTAKE));
    }

    /**************/
    /*** AUTONS ***/
    /**************/

    /** This method is used to configure the autonomous commands. */
    public void configureAutons() {
        AutonFactory factory = new AutonFactory(swerve);
    }

    public void configureSysID() {}

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return The command to run in autonomous
     */
    public Auton getAutonomousCommand() {
        return autonChooser.get();
    }

    public void onAutonChanged(Consumer<Auton> callback) {
        autonChooser.onChange(callback);
    }
}
