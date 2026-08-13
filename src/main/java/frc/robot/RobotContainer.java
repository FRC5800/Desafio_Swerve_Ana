package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.SwerveSubsystem;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.PS4Controller;
import edu.wpi.first.wpilibj.PS4Controller.Button;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

public class RobotContainer {
  private final SwerveSubsystem swerveDrive = new SwerveSubsystem();

  private final Joystick controller =
      new Joystick(OperatorConstants.kDriverControllerPort);

  
  public RobotContainer() {

    configureBindings();
  }

  private void configureBindings() {
    swerveDrive.setDefaultCommand(swerveDrive.driveTeleop(
      controller::getY, controller::getX, controller::getZ
    ));     
    new JoystickButton(controller, PS4Controller.Button.kSquare.value).onTrue(swerveDrive.resetPoseByAlliance());
    new JoystickButton(controller, PS4Controller.Button.kCircle.value).whileTrue(swerveDrive.commandGirar());

  }

  public Command getAutonomousCommand() {
    return null;
  }
}
