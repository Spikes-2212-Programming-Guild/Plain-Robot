// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandPS4Controller;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import swervelib.SwerveInputStream;

import java.io.File;

public class Robot extends TimedRobot {

    private final SwerveSubsystem swerve = new SwerveSubsystem(
            new File(Filesystem.getDeployDirectory(), "swerve")
    );

    public Robot() {

    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
    }

    @Override
    public void disabledInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void disabledPeriodic() {

    }

    @Override
    public void autonomousInit() {
    }

    @Override
    public void autonomousPeriodic() {
    }

    @Override
    public void teleopInit() {
        swerve.resetOdometry(Pose2d.kZero);
        CommandPS4Controller driverController = new CommandPS4Controller(0);


        SwerveInputStream driveAngularVelocity =
                SwerveInputStream.of(
                                swerve.getSwerveDrive(),
                                () -> driverController.getLeftY(),
                                () -> driverController.getLeftX()
                        )
                        .withControllerRotationAxis(() -> driverController.getRightX())
                        .deadband(0.05)
                        .scaleTranslation(0.8)
                        .scaleRotation(0.8);
        swerve.setDefaultCommand(swerve.driveFieldOriented(driveAngularVelocity));
    }

    @Override
    public void teleopPeriodic() {

    }

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {

    }

    @Override
    public void simulationInit() {

    }

    @Override
    public void simulationPeriodic() {

    }
}
