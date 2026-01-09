// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static double driveMultiplyer = 1;

  public static final class DriveConstants {
    // Driving Parameters - Note that these are not the maximum capable speeds of
    // the robot, rather the allowed maximum speeds
    public static final double kMaxSpeedMetersPerSecond = 4.0;
    public static final double kMaxAngularSpeed = 2 * Math.PI; // radians per second

    // Chassis configuration
    public static final double kTrackWidth = Units.inchesToMeters(26.5);
    // Distance between centers of right and left wheels on robot
    public static final double kWheelBase = Units.inchesToMeters(26.5);
    // Distance between front and back wheels on robot
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Angular offsets of the modules relative to the chassis in radians
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    // SPARK MAX CAN IDs

    public static final int kFrontLeftDrivingCanId = 21;
    public static final int kRearLeftDrivingCanId = 20;
    public static final int kFrontRightDrivingCanId = 22;
    public static final int kRearRightDrivingCanId = 23;

    public static final int kFrontLeftTurningCanId = 11;
    public static final int kRearLeftTurningCanId = 10;
    public static final int kFrontRightTurningCanId = 12;
    public static final int kRearRightTurningCanId = 13;

    public static final boolean kGyroReversed = true;
  }

  public static final class ModuleConstants {
    // The MAXSwerve module can be configured with one of three pinion gears: 12T,
    // 13T, or 14T. This changes the drive speed of the module (a pinion gear with
    // more teeth will result in a robot that drives faster).

    // double check with robotics gang
    public static final int kDrivingMotorPinionTeeth = 13;

    // Calculations required for driving motor conversion factors and feed forward
    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = 0.0762;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 teeth on the wheel's bevel gear, 22 teeth on the first-stage spur gear, 15
    // teeth on the bevel pinion

    //double check with robotics gang
    public static final double kDrivingMotorReduction = (45.0 * 22) / (kDrivingMotorPinionTeeth * 12);
    public static final double kDriveWheelFreeSpeedRps = (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters)
        / kDrivingMotorReduction;
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.05;
  }

  public static final class AutoConstants {
    //come back later
    public static final double kMaxSpeedMetersPerSecond = 3;
    public static final double kMaxAccelerationMetersPerSecondSquared = 3;
    public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;

    public static final double kPXController = 1;
    public static final double kPYController = 1;
    public static final double kPThetaController = 1;

    // These are example values only - DO NOT USE THESE FOR YOUR OWN ROBOT!
    // These characterization values MUST be determined either experimentally or theoretically
    // for *your* robot's drive.
    // The Robot Characterization Toolsuite provides a convenient tool for obtaining these
    // values for your robot.
    public static final double ksVolts = 0.22;
    public static final double kvVoltSecondsPerMeter = 1.98;
    public static final double kaVoltSecondsSquaredPerMeter = 0.2;

    // Example value only - as above, this must be tuned for your drive!
    public static final double kPDriveVel = 8.5;

    // Constraint for the motion profiled robot angle controller
    public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
        kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
  }

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676;
  }

  public static final class PDHConstants {
    public static final int PDH_CAN_ID = 1;
    public static final int NUM_PDH_CHANNELS =24;
  }

  public static class Elevator {
    public static final int kElevatorLeftMotorId = 40;
    public static final int kElevatorRightMotorId = 41;

    public static final int klsBottomCHID = 2;
    public static final int klsTopCHID = 3;


    public static final double kP = 0.1;
    public static final double kI = 0;
    public static final double kD = 0.0;
    public static final double kIZone = 5.0;
    public static final double kG = 0.5;

    public static final double kMaxVelocity = 100;
    public static final double kMaxAcceleration = 50;

    public static final int kMaxCurrent = 40;

    public static final double kStowHeight = 0.0;
    public static final double kGroundAlgaeHeight = 0.0;
    public static final double kScoreAlgaeHeight = 0.0;
    public static final double kL1Height = 0.0;
    public static final double kL2Height = 8.0;
    public static final double kLowAlgaeHeight = 20.8;
    public static final double kL3Height = 28.5;
    public static final double kHighAlgaeHeight = 44;
    public static final double kL4Height = 62;
    public static final double kMaxHeight = 62;

    public static final double kPositionTolerance = 5;
  }

  public static class LinearSlide {
    public static final int kMotorId = 50;

    public static final double kP = 0.05;
    public static final double kI = 0;
    public static final double kD = 0.0;
    public static final double kIZone = 5.0;
    public static final double kG = 0;

    public static final double kMaxVelocity = 160;
    public static final double kMaxAcceleration = 160;

    public static final int kMaxCurrent = 20;

    public static final double kMinPos = -100;
    public static final double kMaxPos = 60;
    public static final double kStowPos = 0;
    public static final double kFrontPos = 60;
    public static final double kBackPos = -85;

    public static final double kPositionTolerance = 5;

  }

  public static class Coral {
    public static final int kLeftMotorId = 30;
    public static final int kRightMotorId = 31;

    public static final int kFrontPECHID = 0;
    public static final int kBackPECHID = 1;

    public static final double kMaxCurrent = 20;

    public static final double kP = 0.0;
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kIZone = 0;

    public static final double kIntakeSpeed = 0.3;
    public static final double kReverseSpeed = -0.3;
    public static final double kL1Speed = 0.4;
    public static final double kL23Speed = 0.4;
    public static final double kL4Speed = 0.1;
    public static final double kIndexSpeed = 0.2;
    public static final double kSpeedDifference = kL1Speed * 0.25;
  }

  public static class Algae {
    // WRIST
    public static final int kWristMotorId = 32;
    public static final int kIntakeMotorId = 33;


    public static final int kMaxWristCurrent = 80;

    public static final double kWristP = 0.01;
    public static final double kWristI = 0.0;
    public static final double kWristD = 0.0;

    public static final double kWristKS = 0.0;
    public static final double kWristKG = 0.0;
    public static final double kWristKV = 0.100;
    public static final double kWristKA = 0.0;

    public static final double kWristOffset = 90;

    public static final double kWristMaxVelocity = 300.0;
    public static final double kWristMaxAcceleration = 600.0;

    public static final double kStowAngle = -10;
    public static final double kReefWristAngle = -55;
    public static final double kGroundWristAngle = -60;
    public static final double kShootWristAngleTop = -15;
    public static final double kShootWristAngleBottom = -35;

    public static final double kWristAngleTolerance = 5;

    // INTAKE
    public static final int kMaxIntakeCurrent = 40;

    public static final double kReefIntakeSpeed = 1;
    public static final double kIntakeShootSpeed = -1;
    public static final double kGroundIntakeSpeed = -1;

    public static final int kGearRatio = 15;
    public static double kIntakeCurrentLimit = 40;
  }

  public static class LEDs {
    public static final int k_PWMId = 9;
    public static final int k_totalLength = 300;
  }
}
