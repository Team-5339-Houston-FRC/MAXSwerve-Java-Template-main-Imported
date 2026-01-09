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
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants;

public class ElevatorSubsystem extends SubsystemBase {

  /*-------------------------------- Private instance variables ---------------------------------*/
  private PeriodicIO mPeriodicIO;

  private SparkMax mLeftMotor;
  private SparkMax mRightMotor;

  private RelativeEncoder mLeftEncoder;
  private SparkClosedLoopController mLeftPIDController;

  private DigitalInput mLowerLimitSwitch;
  private DigitalInput mUpperLimitSwitch;

  private TrapezoidProfile mProfile;
  private TrapezoidProfile.State mCurState = new TrapezoidProfile.State();
  private TrapezoidProfile.State mGoalState = new TrapezoidProfile.State();
  private double prevUpdateTime = Timer.getFPGATimestamp();

  public enum MeasureState {
    DISABLED,
    IDLE,
    MOVING_UP,
    MOVING_DOWN,
    DONE
  }

  private MeasureState measureState = MeasureState.IDLE;
  private double maxEncoderValue = 0;
  private double minEncoderValue = 0;

  public ElevatorSubsystem() {
    super("Elevator");

    mPeriodicIO = new PeriodicIO();

    mLeftMotor = new SparkMax(Constants.Elevator.kElevatorLeftMotorId, MotorType.kBrushless);
    mRightMotor = new SparkMax(Constants.Elevator.kElevatorRightMotorId, MotorType.kBrushless);

    mLeftEncoder = mLeftMotor.getEncoder();
    mLeftPIDController = mLeftMotor.getClosedLoopController();

    mLeftMotor.configure(
        Configs.ElevatorConfigs.ElevatorConfigLM,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    mRightMotor.configure(
        Configs.ElevatorConfigs.ElevatorConfigRM,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    mProfile = new TrapezoidProfile(
        new TrapezoidProfile.Constraints(
            Constants.Elevator.kMaxVelocity,
            Constants.Elevator.kMaxAcceleration));

    mLowerLimitSwitch = new DigitalInput(Constants.Elevator.klsBottomCHID);
    mUpperLimitSwitch = new DigitalInput(Constants.Elevator.klsTopCHID);
  }

  public enum ElevatorState {
    NONE,
    STOW,
    L1,
    L2,
    L3,
    L4,
    A1,
    A2,
    ASHOOT
  }

  private static class PeriodicIO {
    double elevator_target = 0.0;
    double elevator_power = 0.0;
    boolean lowerLS = true;
    boolean UpperLS = true;
    boolean is_elevator_pos_control = false;
    ElevatorState state = ElevatorState.STOW;
  }

  /*-------------------------------- Generic Subsystem Functions --------------------------------*/

  @Override
  public void periodic() {
    readInputs();
    processTasks();
    writeOutputs();
    writeTelemetry();
  }

  private void readInputs() {
    mPeriodicIO.lowerLS = mLowerLimitSwitch.get();
    mPeriodicIO.UpperLS = mUpperLimitSwitch.get();
  }

  private void processTasks() {

  }

  private void writeTelemetry() {
    SmartDashboard.putBoolean("ElevatorSub/Sensors/LowerLS", mPeriodicIO.lowerLS);
    SmartDashboard.putBoolean("ElevatorSub/Sensors/UpperLS", mPeriodicIO.UpperLS);
    SmartDashboard.putString("ElevatorSub/States/State", mPeriodicIO.state.name());
    SmartDashboard.putString("ElevatorSub/States/MeasureState", measureState.name());
    SmartDashboard.putBoolean("ElevatorSub/States/POS_Control", mPeriodicIO.is_elevator_pos_control);

    SmartDashboard.putNumber("ElevatorSub/Position/Current", -mLeftEncoder.getPosition());
    SmartDashboard.putNumber("ElevatorSub/Position/Target", mPeriodicIO.elevator_target);
    SmartDashboard.putNumber("ElevatorSub/Velocity/Current", -mLeftEncoder.getVelocity());
    SmartDashboard.putNumber("ElevatorSub/Power/Power", mPeriodicIO.elevator_power);

    SmartDashboard.putNumber("ElevatorSub/Position/Setpoint", mCurState.position);
    SmartDashboard.putNumber("ElevatorSub/Velocity/Setpoint", mCurState.velocity);

    SmartDashboard.putNumber("ElevatorSub/Current/Left", mLeftMotor.getOutputCurrent());
    SmartDashboard.putNumber("ElevatorSub/Current/Right", mRightMotor.getOutputCurrent());

    SmartDashboard.putNumber("ElevatorSub/Output/Left", mLeftMotor.getAppliedOutput());
    SmartDashboard.putNumber("ElevatorSub/Output/Right", mRightMotor.getAppliedOutput());

    SmartDashboard.putBoolean("ElevatorSub/Command/InPosition", isElevatorAtTargetPosition());

    SmartDashboard.putBoolean("Telop/Elevator/UpperLS", mPeriodicIO.UpperLS);
    SmartDashboard.putBoolean("Telop/Elevator/LowerLS", mPeriodicIO.lowerLS);
    SmartDashboard.putString("Telop/Elevator/State", mPeriodicIO.state.name());
    SmartDashboard.putBoolean("Telop/Elevator/AtTargetPos", isElevatorAtTargetPosition());

  }

  public void stop() {
    mPeriodicIO.is_elevator_pos_control = false;
    mPeriodicIO.elevator_power = 0.0;

    mLeftMotor.set(0.0);
  }

  public void reset() {
    mLeftEncoder.setPosition(0.0);
  }

  /*---------------------------------- Custom Public Functions ----------------------------------*/

  public ElevatorState getElevatorState() {
    return mPeriodicIO.state;
  }

  public void runMeasureMinMax(boolean enabled) {
    if (!enabled) {
      measureState = MeasureState.DISABLED;
    }
    switch (measureState) {
      case DISABLED:
        stop();
      case IDLE:
        reset();
        // Start moving up
        setElevatorPower(-0.3);
        measureState = MeasureState.MOVING_UP;
        break;

      case MOVING_UP:
        // Check if upper limit switch is triggered
        if (mPeriodicIO.UpperLS) {
          setElevatorPower(0); // Stop the elevator
          maxEncoderValue = mLeftMotor.getEncoder().getPosition(); // Record the max encoder value
          setElevatorPower(0.3); // Start moving down
          measureState = MeasureState.MOVING_DOWN;
        }
        break;

      case MOVING_DOWN:
        // Check if lower limit switch is triggered
        if (mPeriodicIO.lowerLS) {
          setElevatorPower(0); // Stop the elevator
          minEncoderValue = mLeftMotor.getEncoder().getPosition(); // Record the min encoder value
          measureState = MeasureState.DONE;
        }
        break;

      case DONE:
        // Log the max and min encoder values
        SmartDashboard.putNumber("ElevatorSub/Measured/Min", minEncoderValue);
        SmartDashboard.putNumber("ElevatorSub/Measured/Max", maxEncoderValue);
        // Reset state to IDLE for next measurement
        measureState = MeasureState.IDLE;
        break;
    }
  }

  public void setElevatorPower(double power) {
    mPeriodicIO.is_elevator_pos_control = false;
    mPeriodicIO.elevator_power = power;
  }

  public void goToElevatorStow() {
    mPeriodicIO.is_elevator_pos_control = true;
    mPeriodicIO.elevator_target = Constants.Elevator.kStowHeight;
    mPeriodicIO.state = ElevatorState.STOW;
  }

  public void goToElevatorL2() {
    mPeriodicIO.is_elevator_pos_control = true;
    mPeriodicIO.elevator_target = Constants.Elevator.kL2Height;
    mPeriodicIO.state = ElevatorState.L2;
  }

  public void goToElevatorL3() {
    mPeriodicIO.is_elevator_pos_control = true;
    mPeriodicIO.elevator_target = Constants.Elevator.kL3Height;
    mPeriodicIO.state = ElevatorState.L3;
  }

  public void goToElevatorL4() {
    mPeriodicIO.is_elevator_pos_control = true;
    mPeriodicIO.elevator_target = Constants.Elevator.kL4Height;
    mPeriodicIO.state = ElevatorState.L4;
  }

  public void goToAlgaeLow() {
    mPeriodicIO.is_elevator_pos_control = true;
    mPeriodicIO.elevator_target = Constants.Elevator.kLowAlgaeHeight;
    mPeriodicIO.state = ElevatorState.A1;
  }

  public void goToAlgaeHigh() {
    mPeriodicIO.is_elevator_pos_control = true;
    mPeriodicIO.elevator_target = Constants.Elevator.kHighAlgaeHeight;
    mPeriodicIO.state = ElevatorState.A2;
  }

  public void goToElevPosRaw(double pos) {
    if (Constants.Elevator.kStowHeight < pos && pos < Constants.Elevator.kMaxHeight) {
      mPeriodicIO.elevator_target = pos;
    }
  }

  public void goToElevatorPosition(ElevatorState elevatorTargetPosition) {
    mPeriodicIO.is_elevator_pos_control = true;
    mPeriodicIO.state = elevatorTargetPosition;
    switch (elevatorTargetPosition) {
      case NONE:
      case ASHOOT:
      case STOW:
        mPeriodicIO.elevator_target = Constants.Elevator.kStowHeight;
        break;
      case L1:
        mPeriodicIO.elevator_target = Constants.Elevator.kL1Height;
        break;
      case L2:
        mPeriodicIO.elevator_target = Constants.Elevator.kL2Height;
        break;
      case L3:
        mPeriodicIO.elevator_target = Constants.Elevator.kL3Height;
        break;
      case L4:
        mPeriodicIO.elevator_target = Constants.Elevator.kL4Height;
        break;
      case A1:
        mPeriodicIO.elevator_target = Constants.Elevator.kLowAlgaeHeight;
        break;
      case A2:
        mPeriodicIO.elevator_target = Constants.Elevator.kHighAlgaeHeight;
        break;

      default:
        mPeriodicIO.elevator_target = Constants.Elevator.kStowHeight;
        break;
    }
  }

  /*
   * public enum ElevatorState {
   * NONE,
   * STOW,
   * L2,
   * L3,
   * L4,
   * A1,
   * A2
   * }
   */

  /*
   * public Command setElevatorPostion(double elevatorTargetPosition) {
   * 
   * return Commands.parallel(
   * run(
   * () -> {
   * double curTime = Timer.getFPGATimestamp();
   * double dt = curTime - prevUpdateTime;
   * prevUpdateTime = curTime;
   * 
   * // Update goal
   * mGoalState.position = mPeriodicIO.elevator_target;
   * 
   * // Calculate new state
   * prevUpdateTime = curTime;
   * mCurState = mProfile.calculate(dt, mCurState, mGoalState);
   * 
   * // Set PID controller to new state
   * mLeftPIDController.setReference(
   * -mCurState.position,
   * SparkBase.ControlType.kPosition,
   * ClosedLoopSlot.kSlot0,
   * Constants.Elevator.kG,
   * ArbFFUnits.kVoltage);
   * }),
   * 
   * Commands.waitUntil(() -> Math.abs(
   * mLeftMotor.getEncoder().getPosition() - mGoalState.position) <
   * Constants.Elevator.kPositionTolerance));
   * }
   */

  public boolean isElevatorAtTargetPosition() {
    return Math.abs(
        -mLeftMotor.getEncoder().getPosition() - mPeriodicIO.elevator_target) < Constants.Elevator.kPositionTolerance;
  }

  private void writeOutputs() {
    double curTime = Timer.getFPGATimestamp();
    double dt = curTime - prevUpdateTime;
    prevUpdateTime = curTime;

    if (mPeriodicIO.is_elevator_pos_control) {
      // Update goal
      mGoalState.position = mPeriodicIO.elevator_target;

      // Calculate new state
      prevUpdateTime = curTime;
      mCurState = mProfile.calculate(dt, mCurState, mGoalState);

      // Set PID controller to new state
      mLeftPIDController.setReference(
          -mCurState.position,
          SparkBase.ControlType.kPosition,
          ClosedLoopSlot.kSlot0,
          Constants.Elevator.kG,
          ArbFFUnits.kVoltage);
    } else {
      mCurState.position = -mLeftEncoder.getPosition();
      mCurState.velocity = 0;
      mLeftMotor.set(mPeriodicIO.elevator_power);
    }
  }

  /*---------------------------------- Custom Private Functions ---------------------------------*/
}