// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.io.File;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.hardware.CANcoder;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;

import static frc.robot.Constants.SwerveConstants.*;

/**
 * Swerve drive subsystem. Reads its physical configuration from
 * {@code src/main/deploy/swerve/swervedrive.json} at construction time.
 */
public class SwerveSubsystem extends SubsystemBase {

  private static final double kMaxSpeedFraction = 1.0;

  private final File directory = new File(Filesystem.getDeployDirectory(), "swerve");
  private final SwerveDrive swerveDrive;

  private final CANcoder frontLeftCancoder  = new CANcoder(kFrontLeftCancoderId);
  private final CANcoder frontRightCancoder = new CANcoder(kFrontRightCancoderId);
  private final CANcoder backLeftCancoder   = new CANcoder(kBackLeftCancoderId);
  private final CANcoder backRightCancoder  = new CANcoder(kBackRightCancoderId);

  /** Creates a new SwerveSubsystem. */
  public SwerveSubsystem() {
    try {
      swerveDrive = new SwerveParser(directory).createSwerveDrive(kMaxSpeedFraction);
      swerveDrive.setModuleEncoderAutoSynchronize(true, 1);
    } catch (Exception e) {
      throw new RuntimeException("Failed to parse swerve deploy directory: " + directory, e);
    }
    swerveDrive.setGyro(new Rotation3d(0, 0, 0));
  }

  /**
   * Default teleop drive. Inputs are normalised [-1, 1] sticks from the controller.
   */
  public Command driveTeleop(
      DoubleSupplier translationX,
      DoubleSupplier translationY,
      DoubleSupplier angularRotationX) {
    return run(() -> {
      swerveDrive.drive(
          new Translation2d(
              -translationX.getAsDouble() * swerveDrive.getMaximumChassisVelocity(),
              -translationY.getAsDouble() * swerveDrive.getMaximumChassisVelocity()),
          -angularRotationX.getAsDouble() * swerveDrive.getMaximumChassisAngularVelocity(),
          true,
          false);
    });
  }

  /**
   * Spin in place at {@link SwerveConstants#kSpinRotationFraction} of maximum angular velocity.
   * Fraction-based so the value scales automatically when the robot's max angular vel is tuned.
   */
  public Command commandGirar() {
    return run(() -> swerveDrive.drive(
        new Translation2d(0, 0),
        kSpinRotationFraction * swerveDrive.getMaximumChassisAngularVelocity(),
        true,
        false));
  }

  public void resetOdometry(Pose2d pose) {
    swerveDrive.resetOdometry(pose);
  }

  /**
   * Reset the robot's pose to the alliance's start position. If the alliance is
   * unknown (no FMS / DS not ready), fail loudly via {@link DriverStation#reportError}
   * instead of silently picking a wrong pose — wrong initial pose is the #1 cause of
   * "auto drove into the wall" incidents.
   */
  public Command resetPoseByAlliance() {
    return new InstantCommand(() -> {
      var alliance = DriverStation.getAlliance();
      if (alliance.isEmpty()) {
        DriverStation.reportError(
            "resetPoseByAlliance: alliance unknown, refusing to reset odometry", false);
        return;
      }
      Pose2d startPose = (alliance.get() == DriverStation.Alliance.Blue)
          ? kBlueStartPose
          : kRedStartPose;
      this.resetOdometry(startPose);
    });
  }

  /**
   * CANcoder absolute position in degrees. Phoenix 6 reports a
   * {@code StatusSignal<Angle>} whose value is in the SI unit (radians); the
   * historical bug here was multiplying that by 360 directly, producing
   * nonsense on the dashboard. Use the unit-aware converter instead.
   */
  public static double getCancoderDegrees(CANcoder cancoder) {
    return cancoder.getAbsolutePosition().getValue().in(edu.wpi.first.units.Units.Degrees);
  }

  @Override
  public void periodic() {
    // Module order in swervedrive.json: [FL, FR, BL, BR] — index 0..3.
    var modules = swerveDrive.getModules();
    var pose = swerveDrive.getPose();

    SmartDashboard.putNumber("Cancoder/FL", getCancoderDegrees(frontLeftCancoder));
    SmartDashboard.putNumber("Cancoder/FR", getCancoderDegrees(frontRightCancoder));
    SmartDashboard.putNumber("Cancoder/BL", getCancoderDegrees(backLeftCancoder));
    SmartDashboard.putNumber("Cancoder/BR", getCancoderDegrees(backRightCancoder));

    SmartDashboard.putNumber("Module/AbsPos/0", modules[0].getAbsolutePosition()); // FL
    SmartDashboard.putNumber("Module/AbsPos/1", modules[1].getAbsolutePosition()); // FR
    SmartDashboard.putNumber("Module/AbsPos/2", modules[2].getAbsolutePosition()); // BL
    SmartDashboard.putNumber("Module/AbsPos/3", modules[3].getAbsolutePosition()); // BR

    SmartDashboard.putNumber("Module/Velocity/0", modules[0].getDriveMotor().getVelocity());
    SmartDashboard.putNumber("Module/Velocity/1", modules[1].getDriveMotor().getVelocity());
    SmartDashboard.putNumber("Module/Velocity/2", modules[2].getDriveMotor().getVelocity());
    SmartDashboard.putNumber("Module/Velocity/3", modules[3].getDriveMotor().getVelocity());

    SmartDashboard.putNumber("Pose/X", pose.getX());
    SmartDashboard.putNumber("Pose/Y", pose.getY());
    SmartDashboard.putNumber("Pose/Heading", pose.getRotation().getDegrees());
  }
}