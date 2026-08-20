// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.PS4Controller;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.SwerveSubsystem;

public class RobotContainer {
  private final SwerveSubsystem swerveDrive = new SwerveSubsystem();

  private final Joystick controller =
      new Joystick(OperatorConstants.kDriverControllerPort);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    swerveDrive.setDefaultCommand(swerveDrive.driveTeleop(
        controller::getY,
        controller::getX,
        controller::getZ));

    new JoystickButton(controller, PS4Controller.Button.kSquare.value)
        .onTrue(swerveDrive.resetPoseByAlliance());

    new JoystickButton(controller, PS4Controller.Button.kCircle.value)
        .whileTrue(swerveDrive.commandGirar());
  }

  public Command getAutonomousCommand() {
    return null;
  }
}