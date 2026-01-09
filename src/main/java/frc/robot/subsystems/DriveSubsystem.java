// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.MutDistance;
import edu.wpi.first.units.measure.MutLinearVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.studica.frc.AHRS;

import choreo.trajectory.SwerveSample;
import frc.robot.Constants.DriveConstants;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public class DriveSubsystem extends SubsystemBase {
  // Create MAXSwerveModules
  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(
      DriveConstants.kFrontLeftDrivingCanId,
      DriveConstants.kFrontLeftTurningCanId,
      DriveConstants.kFrontLeftChassisAngularOffset);

  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(
      DriveConstants.kFrontRightDrivingCanId,
      DriveConstants.kFrontRightTurningCanId,
      DriveConstants.kFrontRightChassisAngularOffset);

  private final MAXSwerveModule m_rearLeft = new MAXSwerveModule(
      DriveConstants.kRearLeftDrivingCanId,
      DriveConstants.kRearLeftTurningCanId,
      DriveConstants.kBackLeftChassisAngularOffset);

  private final MAXSwerveModule m_rearRight = new MAXSwerveModule(
      DriveConstants.kRearRightDrivingCanId,
      DriveConstants.kRearRightTurningCanId,
      DriveConstants.kBackRightChassisAngularOffset);

  // PID controllers
  PIDController xController = new PIDController(1.0, 0.0, 0.0);
  PIDController yController = new PIDController(1.0, 0.0, 0.0);
  PIDController headingController = new PIDController(1.25, 0.0, 1.75);

  // The gyro sensor
  private AHRS m_ahrs = new AHRS(AHRS.NavXComType.kMXP_SPI);

  // Mutable holder for unit-safe voltage values, persisted to avoid reallocation.
  private final MutVoltage m_appliedVoltage = Volts.mutable(0);
  // Mutable holder for unit-safe linear distance values, persisted to avoid reallocation.
  private final MutDistance m_distance = Meters.mutable(0);
  // Mutable holder for unit-safe linear velocity values, persisted to avoid reallocation.
  private final MutLinearVelocity m_velocity = MetersPerSecond.mutable(0);
 
  // Create the SysId routine
  SysIdRoutine sysIdRoutine = new SysIdRoutine(
    new SysIdRoutine.Config(),
    new SysIdRoutine.Mechanism(
      voltage -> {
        SwerveModuleState state = new SwerveModuleState();
        m_frontLeft.setDesiredVoltageState(voltage, state);
        m_frontRight.setDesiredVoltageState(voltage, state);
        m_rearLeft.setDesiredVoltageState(voltage, state);
        m_rearRight.setDesiredVoltageState(voltage, state);
      },
      log -> {
        log.motor("front-left")
           .voltage(
              m_appliedVoltage.mut_replace(m_frontLeft.getVoltage(),Volts))
           .linearPosition(m_distance.mut_replace(m_frontLeft.getPosition().distanceMeters, Meters))
           .linearVelocity(m_velocity.mut_replace(m_frontLeft.getDriveVelocity(),MetersPerSecond));

           log.motor("front-right")
           .voltage(
              m_appliedVoltage.mut_replace(m_frontRight.getVoltage(),Volts))
           .linearPosition(m_distance.mut_replace(m_frontRight.getPosition().distanceMeters, Meters))
           .linearVelocity(m_velocity.mut_replace(m_frontRight.getDriveVelocity(),MetersPerSecond));

           log.motor("rear-left")
           .voltage(
              m_appliedVoltage.mut_replace(m_rearLeft.getVoltage(),Volts))
           .linearPosition(m_distance.mut_replace(m_rearLeft.getPosition().distanceMeters, Meters))
           .linearVelocity(m_velocity.mut_replace(m_rearLeft.getDriveVelocity(),MetersPerSecond));

           log.motor("rear-right")
           .voltage(
              m_appliedVoltage.mut_replace(m_rearRight.getVoltage(),Volts))
           .linearPosition(m_distance.mut_replace(m_rearRight.getPosition().distanceMeters, Meters))
           .linearVelocity(m_velocity.mut_replace(m_rearRight.getDriveVelocity(),MetersPerSecond));
          
      },
      this
    )
  );

  // Odometry class for tracking robot pose
  SwerveDriveOdometry m_odometry = new SwerveDriveOdometry(
      DriveConstants.kDriveKinematics,
      Rotation2d.fromDegrees(-(-(m_ahrs.getAngle()))),
      new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
      });

  /** Creates a new DriveSubsystem. */
  public DriveSubsystem() {
  }

  @Override
  public void periodic() {
    // Update the odometry in the periodic block
    m_odometry.update(
        Rotation2d.fromDegrees(-(m_ahrs.getAngle())),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        });

    SmartDashboard.putNumber("front-left desired angle", m_frontLeft.getDesiredState());
    SmartDashboard.putNumber("front-right desired angle", m_frontRight.getDesiredState());
    SmartDashboard.putNumber("back-left desired angle", m_rearLeft.getDesiredState());
    SmartDashboard.putNumber("back-right desired angle", m_rearRight.getDesiredState());

    SmartDashboard.putNumber("heading", getHeading());

    SmartDashboard.putNumber("getX",getPose().getX());
    SmartDashboard.putNumber("getY",getPose().getY());
    SmartDashboard.putNumber("getRot",getPose().getRotation().getDegrees());

    SmartDashboard.putNumber("front left distance", m_frontLeft.getPosition().distanceMeters);
    SmartDashboard.putNumber("front left rotation", m_frontLeft.getPosition().angle.getDegrees());
    SmartDashboard.putNumber("front right distance", m_frontRight.getPosition().distanceMeters);
    SmartDashboard.putNumber("front right rotation", m_frontRight.getPosition().angle.getDegrees());
    SmartDashboard.putNumber("rear left distance", m_rearLeft.getPosition().distanceMeters);
    SmartDashboard.putNumber("rear left rotation", m_rearLeft.getPosition().angle.getDegrees());
    SmartDashboard.putNumber("rear right distance", m_rearRight.getPosition().distanceMeters);
    SmartDashboard.putNumber("rear right rotation", m_rearRight.getPosition().angle.getDegrees());

    SmartDashboard.putNumber("DriveSub/LF/CurrentDrive", m_frontLeft.getDrivingMotorCurrent());
    SmartDashboard.putNumber("DriveSub/LF/CurrentTurn", m_frontLeft.getTurningMotorCurrent());
    SmartDashboard.putNumber("DriveSub/LF/VoltageDrive", m_frontLeft.getDrivingMotorVoltage());
    SmartDashboard.putNumber("DriveSub/LF/VoltageTurn", m_frontLeft.getTurningMotorVoltage());

    SmartDashboard.putNumber("DriveSub/LR/CurrentDrive", m_rearLeft.getDrivingMotorCurrent());
    SmartDashboard.putNumber("DriveSub/LR/CurrentTurn", m_rearLeft.getTurningMotorCurrent());
    SmartDashboard.putNumber("DriveSub/LR/VoltageDrive", m_rearLeft.getDrivingMotorVoltage());
    SmartDashboard.putNumber("DriveSub/LR/VoltageTurn", m_rearLeft.getTurningMotorVoltage());

    SmartDashboard.putNumber("DriveSub/RF/CurrentDrive", m_frontRight.getDrivingMotorCurrent());
    SmartDashboard.putNumber("DriveSub/RF/CurrentTurn", m_frontRight.getTurningMotorCurrent());
    SmartDashboard.putNumber("DriveSub/RF/VoltageDrive", m_frontRight.getDrivingMotorVoltage());
    SmartDashboard.putNumber("DriveSub/RF/VoltageTurn", m_frontRight.getTurningMotorVoltage());

    SmartDashboard.putNumber("DriveSub/RR/CurrentDrive", m_rearRight.getDrivingMotorCurrent());
    SmartDashboard.putNumber("DriveSub/RR/CurrentTurn", m_rearRight.getTurningMotorCurrent());
    SmartDashboard.putNumber("DriveSub/RR/VoltageDrive", m_rearRight.getDrivingMotorVoltage());
    SmartDashboard.putNumber("DriveSub/RR/VoltageTurn", m_rearRight.getTurningMotorVoltage()); 

    double[] modulePositionsArray = {2, 3, 4, 7, 3};

    SmartDashboard.putNumberArray("test", modulePositionsArray);
  }

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysIdRoutine.quasistatic(direction);
  }
  
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysIdRoutine.dynamic(direction);
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  public Pose2d getPose() {
    return m_odometry.getPoseMeters();
  }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */

  // todo
  public void resetOdometry(Pose2d pose) {
    m_odometry.resetPosition(
        Rotation2d.fromDegrees(-(m_ahrs.getAngle())),
        new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
        },
        pose);
  }

  public void putPIDs() {
    SmartDashboard.putNumber("xControllerP", xController.getP());
    SmartDashboard.putNumber("xControllerI", xController.getI());
    SmartDashboard.putNumber("xControllerD", xController.getD());
    SmartDashboard.putNumber("yControllerP", yController.getP());
    SmartDashboard.putNumber("yControllerI", yController.getI());
    SmartDashboard.putNumber("yControllerD", yController.getD());
    SmartDashboard.putNumber("hControllerP", headingController.getP());
    SmartDashboard.putNumber("hControllerI", headingController.getI());
    SmartDashboard.putNumber("hControllerD", headingController.getD());
  }
  
  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed        Speed of the robot in the x direction (forward).
   * @param ySpeed        Speed of the robot in the y direction (sideways).
   * @param rot           Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y speeds are relative to the
   *                      field.
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    // Convert the commanded speeds into the correct units for the drivetrain
    double xSpeedDelivered = xSpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeedDelivered = ySpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotDelivered = rot * DriveConstants.kMaxAngularSpeed;

    SmartDashboard.putNumber("rotation delivered", rotDelivered);

    var swerveModuleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(
        fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered,
                Rotation2d.fromDegrees(-(m_ahrs.getAngle())))
            : new ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered));
    SwerveDriveKinematics.desaturateWheelSpeeds(
        swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_rearLeft.setDesiredState(swerveModuleStates[2]);
    m_rearRight.setDesiredState(swerveModuleStates[3]);

    headingController.enableContinuousInput(-Math.PI, Math.PI);
  }

  /**
   * Sets the wheels into an X formation to prevent movement.
   */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Sets the swerve ModuleStates.
   *
   * @param desiredStates The desired SwerveModule states.
   */
  public void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_rearLeft.setDesiredState(desiredStates[2]);
    m_rearRight.setDesiredState(desiredStates[3]);
  }

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Zeroes the heading of the robot. */
  public void zeroHeading() {
    m_ahrs.reset();
  }

  public void zeroAndReset() {
    zeroHeading();
    resetOdometry(new Pose2d(0,0,new Rotation2d(0,0)));
  }
  
  public void followTrajectory(SwerveSample sample) {
        // Get the current pose of the robot
        Pose2d pose = getPose();

        // Generate the next speeds for the robot
        double sampleVelX = sample.vx + xController.calculate(pose.getX(), sample.x);
        double sampleVelY = sample.vy + yController.calculate(pose.getY(), sample.y);
        double sampleOmega = sample.omega + headingController.calculate(pose.getRotation().getRadians(), sample.heading);

        // Apply the generated speeds
        SmartDashboard.putNumber("sampleVelX",sampleVelX);
        SmartDashboard.putNumber("sampleVelY",sampleVelY);
        SmartDashboard.putNumber("sampleOmega",sampleOmega);
        drive(sampleVelX * 0.15, sampleVelY * 0.15, sampleOmega * 0.15, true);
    }

  /**
   * Returns the heading of the robot.
   *
   * @return the robot's heading in degrees, from -180 to 180
   */
  public double getHeading() {
    return Rotation2d.fromDegrees(-(m_ahrs.getAngle())).getDegrees();
  }

  /**
   * Returns the turn rate of the robot.
   *
   * @return The turn rate of the robot, in degrees per second
   */
  public double getTurnRate() {
    return m_ahrs.getRate() * (DriveConstants.kGyroReversed ? -1.0 : 1.0);
  }
}
