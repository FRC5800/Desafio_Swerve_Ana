// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class SwerveConstants {
    // CANcoder IDs (must match swervedrive.json module order: FL, FR, BL, BR)
    public static final int kFrontLeftCancoderId  = 11;
    public static final int kFrontRightCancoderId = 12;
    public static final int kBackLeftCancoderId   = 14;
    public static final int kBackRightCancoderId  = 13;

    // Tunable rotation speed for the spin-in-place "Girar" command, in [-1, 1] of
    // maximum chassis angular velocity. Stays consistent with driveTeleop() scaling.
    public static final double kSpinRotationFraction = 0.5;

    // Starting poses per alliance. Heading in degrees matches the 2026 field layout.
    public static final Pose2d kBlueStartPose =
        new Pose2d(3.560, 4.035, Rotation2d.fromDegrees(0));
    public static final Pose2d kRedStartPose =
        new Pose2d(12.977, 4.035, Rotation2d.fromDegrees(0));
  }
}