// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.io.File;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix.sensors.PigeonIMU;

import edu.wpi.first.wpilibj.Filesystem;
import swervelib.parser.SwerveParser;
import swervelib.SwerveDrive;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SwerveSubsystem extends SubsystemBase {

  double maximumSpeed = Units.feetToMeters(4.5);
  File directory = new File(Filesystem.getDeployDirectory(),"swerve");
  SwerveDrive  swerveDrive;
  PigeonIMU pigeon = new PigeonIMU(20);

  /** Creates a new SwerveSubsystem. */
  public SwerveSubsystem() {
  try
  {
    swerveDrive = new SwerveParser(directory).createSwerveDrive(maximumSpeed);
  }
  catch (Exception e) {
    e.printStackTrace();
  }
  }

  public Command driveTeleop (DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX)
   {
    return run(() -> {
      swerveDrive.drive(new Translation2d(translationX.getAsDouble() * swerveDrive.getMaximumChassisVelocity(),
        translationY.getAsDouble() * swerveDrive.getMaximumChassisVelocity()),
      angularRotationX.getAsDouble() * swerveDrive.getMaximumChassisAngularVelocity(),
      true,
      false);
    });
  }
  
  @Override
  public void periodic() {
  //swerveDrive.setGyro(new Rotation3d(Units.degreesToRadians(pigeon.getRoll()),Units.degreesToRadians(pigeon.getPitch()),Units.degreesToRadians(pigeon.getYaw())));
  }
}
