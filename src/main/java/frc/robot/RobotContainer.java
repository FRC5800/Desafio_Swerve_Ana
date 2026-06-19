package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.SwerveSubsystem;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;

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
  }

  public Command getAutonomousCommand() {
    return null;
  }
}
