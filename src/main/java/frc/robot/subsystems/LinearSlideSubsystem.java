// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants;

public class LinearSlideSubsystem extends SubsystemBase {

  private PeriodicIO mPeriodicIO;

  private SparkMax mSlideMotor;

  private RelativeEncoder mSlideEncoder;
  private SparkClosedLoopController mSlidePIDController;

  private TrapezoidProfile mProfile;
  private TrapezoidProfile.State mCurState = new TrapezoidProfile.State();
  private TrapezoidProfile.State mGoalState = new TrapezoidProfile.State();
  private double prevUpdateTime = Timer.getFPGATimestamp();


  private static class PeriodicIO {
    double slide_target = 0.0;
    double slide_power = 0.0;
    boolean is_slide_pos_control = false;
    SlideState state = SlideState.STOW;
  }

  public enum SlideState {
    NONE,
    STOW,
    Front,
    Back
  }


  /** Creates
   *  a new LinearSlide. */
  public LinearSlideSubsystem() {
    super("LinearSlide");

    mPeriodicIO = new PeriodicIO();

    mSlideMotor = new SparkMax(Constants.LinearSlide.kMotorId, MotorType.kBrushless);

    mSlideEncoder = mSlideMotor.getEncoder();
    mSlidePIDController = mSlideMotor.getClosedLoopController();

    mSlideMotor.configure(
        Configs.LinearSlideConfigs.SlideConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  
    mProfile = new TrapezoidProfile(
        new TrapezoidProfile.Constraints(
            Constants.LinearSlide.kMaxVelocity,
            Constants.LinearSlide.kMaxAcceleration));
  }

  @Override
  public void periodic() {
    readInputs();
    processTasks();
    writeOutputs();
    writeTelemetry();
  }

  private void readInputs() {

  }

  private void processTasks() {
    
  }

  private void writeOutputs() {
    double curTime = Timer.getFPGATimestamp();
    double dt = curTime - prevUpdateTime;
    prevUpdateTime = curTime;

    if (mPeriodicIO.is_slide_pos_control) {
      // Update goal
      mGoalState.position = mPeriodicIO.slide_target;

      // Calculate new state
      prevUpdateTime = curTime;
      mCurState = mProfile.calculate(dt, mCurState, mGoalState);

      SmartDashboard.putNumber("debug/Target", mGoalState.position);
      SmartDashboard.putNumber("debug/Current", mCurState.position);


      // Set PID controller to new state
      mSlidePIDController.setReference(
          mCurState.position,
          SparkBase.ControlType.kPosition,
          ClosedLoopSlot.kSlot0,
          Constants.LinearSlide.kG,
          ArbFFUnits.kVoltage);
    } else {
      mCurState.position = mSlideEncoder.getPosition();
      mCurState.velocity = 0;
      mSlideMotor.set(mPeriodicIO.slide_power);
    }
  }

  private void writeTelemetry() {
    SmartDashboard.putString("LinearSlideSub/States/State", mPeriodicIO.state.name());
    SmartDashboard.putBoolean("LinearSlideSub/States/POS_Control", mPeriodicIO.is_slide_pos_control);

    SmartDashboard.putNumber("LinearSlideSub/Position/Current", mSlideEncoder.getPosition());
    SmartDashboard.putNumber("LinearSlideSub/Position/Target", mPeriodicIO.slide_target);
    SmartDashboard.putNumber("LinearSlideSub/Velocity/Current", mSlideEncoder.getVelocity());
    SmartDashboard.putNumber("LinearSlideSub/Power/Power", mPeriodicIO.slide_power);

    SmartDashboard.putNumber("LinearSlideSub/Position/Setpoint", mCurState.position);
    SmartDashboard.putNumber("LinearSlideSub/Velocity/Setpoint", mCurState.velocity);

    SmartDashboard.putNumber("LinearSlideSub/Motor/Current", mSlideMotor.getOutputCurrent());

    SmartDashboard.putNumber("LinearSlideSub/Motor/Output", mSlideMotor.getAppliedOutput());

    SmartDashboard.putBoolean("Telop/Slide/SlideAtTargetPos", isSlideAtTargetPosition());
    SmartDashboard.putString("Telop/Slide/State", mPeriodicIO.state.name());

  }

  public void stop() {
    mPeriodicIO.is_slide_pos_control = false;
    mPeriodicIO.slide_power = 0.0;

    mSlideMotor.set(0.0);
  }

  public void reset() {
    mSlideEncoder.setPosition(0.0);
  }

  public SlideState getState() {
    return mPeriodicIO.state;
  }

  public void setSlidePower(double power) {
    mPeriodicIO.is_slide_pos_control = false;
    mPeriodicIO.slide_power = power;
  }

 

  public void goToSlidePosition(SlideState slideTargetPosition) {
    mPeriodicIO.is_slide_pos_control = true;
    mPeriodicIO.state = slideTargetPosition;

    SmartDashboard.putString("testtarget", slideTargetPosition.name());

    switch (slideTargetPosition) {
      case Front:
        mPeriodicIO.slide_target = Constants.LinearSlide.kFrontPos;
        break;
      case Back:
        mPeriodicIO.slide_target = Constants.LinearSlide.kBackPos;
        break;
      case NONE:
      case STOW:
        mPeriodicIO.slide_target = Constants.LinearSlide.kStowPos;
        break;
      default:
        mPeriodicIO.slide_target = Constants.LinearSlide.kStowPos;
        break;
    }
    SmartDashboard.putNumber("testtargetpos", mPeriodicIO.slide_target);
  }

  public boolean isSlideAtTargetPosition() {
    return Math.abs(
        mSlideMotor.getEncoder().getPosition() - mPeriodicIO.slide_target) < Constants.LinearSlide.kPositionTolerance;
  }
}
