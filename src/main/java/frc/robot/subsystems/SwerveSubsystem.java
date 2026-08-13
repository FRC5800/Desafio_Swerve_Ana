// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.io.File;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix.sensors.PigeonIMU;
import com.ctre.phoenix6.hardware.CANcoder;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import swervelib.parser.SwerveParser;
import swervelib.SwerveDrive;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SwerveSubsystem extends SubsystemBase {

  private static final double maximumSpeed = 1;
  File directory = new File(Filesystem.getDeployDirectory(),"swerve");
  SwerveDrive  swerveDrive;
  PigeonIMU pigeon = new PigeonIMU(20);
  private static final Pose2d bluePose = new Pose2d(3.560, 4.035, new Rotation2d(0));
  private static final Pose2d redPose  = new Pose2d(12.977, 4.035, new Rotation2d(Math.toRadians(0)));
  CANcoder frontleft = new CANcoder(11);
  CANcoder frontright = new CANcoder(12);
  CANcoder backleft = new CANcoder(14);
  CANcoder backright = new CANcoder(13);

  PIDController pidController = new PIDController(2, 0, 0);

  /** Creates a new SwerveSubsystem. */
  public SwerveSubsystem() {
  try
  {
    swerveDrive = new SwerveParser(directory).createSwerveDrive(maximumSpeed);
    this.swerveDrive.setModuleEncoderAutoSynchronize(true, 1);
  }
  catch (Exception e) {
    throw new RuntimeException(e);
  }
  swerveDrive.setGyro(new Rotation3d(0, 0, 0));
  }

  public Command driveTeleop (DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX)
   {
    return run(() -> {
      swerveDrive.drive(new Translation2d(-translationX.getAsDouble() * swerveDrive.getMaximumChassisVelocity(),
        -translationY.getAsDouble() * swerveDrive.getMaximumChassisVelocity()),
      -angularRotationX.getAsDouble() * swerveDrive.getMaximumChassisAngularVelocity(),
      true,
      false);
    });
  }
public Command commandGirar ()
   {
    return run(() -> {
      swerveDrive.drive(new Translation2d(0, 0), 2, true, false);
    });
  }
  public void resetOdometry(Pose2d pose) {
    swerveDrive.resetOdometry(pose);
  }

  public Command resetPoseByAlliance(){
    return new InstantCommand(() -> {
      var alliance = DriverStation.getAlliance();
      Pose2d inicialPose = (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Blue)
      ? bluePose
      : redPose;
      this.resetOdometry(inicialPose);
    });
  }
  public double getCancoderDegrees(CANcoder cancoder) {
    double rotations = cancoder.getAbsolutePosition().getValueAsDouble();
    return rotations * 360.0;
  }
  
  @Override
  public void periodic() {
if(swerveDrive != null){

      SmartDashboard.putNumber("FR CanCoder", getCancoderDegrees(frontright));
      SmartDashboard.putNumber("FL CanCoder", getCancoderDegrees(frontleft));
      SmartDashboard.putNumber("BR CanCoder", getCancoderDegrees(backright));
      SmartDashboard.putNumber("BL CanCoder", getCancoderDegrees(backleft));
          SmartDashboard.putNumber("Swerve/Encoder Absoluto FL",
    
        swerveDrive.getModules()[0].getAbsolutePosition()); // Front Left
        
    SmartDashboard.putNumber("Swerve/Encoder Absoluto FR", 
        swerveDrive.getModules()[1].getAbsolutePosition()); // Front Right
        
    SmartDashboard.putNumber("Swerve/Encoder Absoluto BL", 
        swerveDrive.getModules()[2].getAbsolutePosition()); // Back Left
        
    SmartDashboard.putNumber("Swerve/Encoder Absoluto BR", 
        swerveDrive.getModules()[3].getAbsolutePosition()); // Back Right
    SmartDashboard.putNumber("X: ", swerveDrive.getPose().getX());
    SmartDashboard.putNumber("Y: ", swerveDrive.getPose().getY());

    SmartDashboard.putNumber("Swerve Module velocity 1", swerveDrive.getModules()[0].getDriveMotor().getVelocity());
    SmartDashboard.putNumber("Swerve Module velocity 2", swerveDrive.getModules()[1].getDriveMotor().getVelocity());
    SmartDashboard.putNumber("Swerve Module velocity 3", swerveDrive.getModules()[2].getDriveMotor().getVelocity());
    SmartDashboard.putNumber("Swerve Module velocity 4", swerveDrive.getModules()[3].getDriveMotor().getVelocity());

    SmartDashboard.putNumber(
    "Heading",
    swerveDrive.getPose().getRotation().getDegrees()
);
      }  }
}
