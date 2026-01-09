package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Configs;
import frc.robot.Constants;

public class CoralSubsystem extends SubsystemBase {

  /*-------------------------------- Private instance variables ---------------------------------*/
  private PeriodicIO mPeriodicIO;

  public enum IntakeState {
    NONE,
    INTAKE,
    REVERSE,
    INDEX,
    READY,
    SCORE_L1,
    SCORE_L23,
    SCORE_L4,
    LOSTCORAL,
    STOP
  }

  private SparkMax mLeftMotor;
  private SparkMax mRightMotor;
  private DigitalInput mFrontPE;
  private DigitalInput mBackPE;

  public CoralSubsystem() {
    super("Coral");

    mPeriodicIO = new PeriodicIO();

    mLeftMotor = new SparkMax(Constants.Coral.kLeftMotorId, MotorType.kBrushless);
    mRightMotor = new SparkMax(Constants.Coral.kRightMotorId, MotorType.kBrushless);

    mLeftMotor.configure(
        Configs.CoralConfigs.coralConfigLM,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    mRightMotor.configure(
        Configs.CoralConfigs.coralConfigRM,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    mFrontPE = new DigitalInput(Constants.Coral.kFrontPECHID);
    mBackPE = new DigitalInput(Constants.Coral.kBackPECHID);
  }

  private static class PeriodicIO {
    double rpm = 0.0;
    double speed_diff = 0.0;
    int index_debounce = 0;
    boolean backPE = false;
    boolean frontPE = false;
    IntakeState state = IntakeState.NONE;
  }

  @Override
  public void periodic() {
    readInputs();
    processTasks();
    writeOutputs();
    writeTelemetry();
  }

  public void defaultCommand() {

  }

  private void readInputs() {
    mPeriodicIO.frontPE = mFrontPE.get();
    mPeriodicIO.backPE = mBackPE.get();
  }

  public void writeOutputs() {
    mLeftMotor.set(mPeriodicIO.rpm - mPeriodicIO.speed_diff);
    mRightMotor.set(mPeriodicIO.rpm);
  }

  private void writeTelemetry() {
    SmartDashboard.putNumber("CoralSub/RPM/target", mPeriodicIO.rpm);
    SmartDashboard.putBoolean("CoralSub/Sensors/FrontPE", mPeriodicIO.frontPE);
    SmartDashboard.putBoolean("CoralSub/Sensors/BackPE", mPeriodicIO.backPE);
    SmartDashboard.putBoolean("CoralSub/States/HasCoral", isHoldingCoral());
    SmartDashboard.putBoolean("CoralSub/States/ElevSafe", isCoralSafeForElevator());
    SmartDashboard.putString("CoralSub/States/State", mPeriodicIO.state.name());

    SmartDashboard.putBoolean("Telop/Coral/HasCoral", isHoldingCoral());
    SmartDashboard.putBoolean("Telop/Coral/ElevatorSafe", isCoralSafeForElevator());
    SmartDashboard.putString("Telop/Coral/State", mPeriodicIO.state.name());




  }

  /*---------------------------------- Custom Public Functions ----------------------------------*/

  public boolean isHoldingCoral() {
    if (mPeriodicIO.backPE == false || mPeriodicIO.frontPE == false) {
      return true;
    } else {
      return false;
    }
  }

  public boolean isCoralSafeForElevator() {
    if (mPeriodicIO.backPE == true) {
      return true;
    } else {
      return false;
    }
  }

  public void intakeCoralAndIndex() {
    if (isHoldingCoral() == false)
    {
      mPeriodicIO.state = IntakeState.INTAKE;
    }
    else if (isCoralSafeForElevator() == false) {
      mPeriodicIO.state = IntakeState.INTAKE;
    }
    else {

    }
  }

  public void reverseCommand() {
    mPeriodicIO.state = IntakeState.REVERSE;
  }

  public void shootCoral(IntakeState pState) {
    mPeriodicIO.state = pState;
  }

  public void indexCommand() {
    mPeriodicIO.state = IntakeState.INDEX;
  }

  public void scoreL1Command() {
    mPeriodicIO.state = IntakeState.SCORE_L1;
  }

  public void scoreL24Command() {
    mPeriodicIO.state = IntakeState.SCORE_L23;
  }

  public void stopCommand() {
    if (mPeriodicIO.state != IntakeState.READY) {
      mPeriodicIO.state = IntakeState.STOP;
    }
  }

  private void processTasks() {
    switch (mPeriodicIO.state) {
      case STOP:
        mPeriodicIO.rpm = 0.0;
        mPeriodicIO.speed_diff = 0.0;
        break;
      case NONE:
        if (isHoldingCoral()) {
          if (isCoralSafeForElevator() == false) {
            mPeriodicIO.state = IntakeState.INDEX;
          }
          else {
            mPeriodicIO.state = IntakeState.READY;
          }
        }
        else {
          mPeriodicIO.state = IntakeState.STOP;
        }
        break;
      case INTAKE:
        mPeriodicIO.speed_diff = 0.0;
        mPeriodicIO.rpm = Constants.Coral.kIntakeSpeed;

        if (mPeriodicIO.backPE == false) {
          mPeriodicIO.index_debounce++;
          if (mPeriodicIO.index_debounce > 30) {
            mPeriodicIO.index_debounce = 0;
            mPeriodicIO.state = IntakeState.INDEX;
          }
        }
        break;

      case INDEX:
        mPeriodicIO.speed_diff = 0.0;
        mPeriodicIO.rpm = Constants.Coral.kIndexSpeed;
        mPeriodicIO.state = IntakeState.INDEX;
        
        if (isCoralSafeForElevator()) {

          mPeriodicIO.rpm = 0.0;
          mPeriodicIO.speed_diff = 0.0;

          if (isHoldingCoral()) {
            mPeriodicIO.state = IntakeState.READY;
          }
          else {
            mPeriodicIO.state = IntakeState.LOSTCORAL;
          }
    
        }
        break;

      case SCORE_L1:
        mPeriodicIO.speed_diff = Constants.Coral.kSpeedDifference;
        mPeriodicIO.rpm = Constants.Coral.kL1Speed;

        if (isHoldingCoral() == false){
          mPeriodicIO.state = IntakeState.STOP;
        }

        break;

      case SCORE_L23:
        mPeriodicIO.speed_diff = 0.0;
        mPeriodicIO.rpm = Constants.Coral.kL23Speed;

        if (isHoldingCoral() == false){
          mPeriodicIO.state = IntakeState.STOP;
        }

        break;

      case SCORE_L4:
        mPeriodicIO.speed_diff = 0.0;
        mPeriodicIO.rpm = Constants.Coral.kL4Speed;

        if (isHoldingCoral() == false){
          mPeriodicIO.state = IntakeState.STOP;
        }

        break;

      case REVERSE:
        mPeriodicIO.speed_diff = 0.0;
        mPeriodicIO.rpm = Constants.Coral.kReverseSpeed;

        break;
      
      case LOSTCORAL:
        break;
      default:
        break;
    }
  }
}