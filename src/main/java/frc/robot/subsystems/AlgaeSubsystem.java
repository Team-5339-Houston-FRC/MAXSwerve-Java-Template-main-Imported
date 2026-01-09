package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
// import frc.robot.wrappers.REVThroughBoreEncoder;

public class AlgaeSubsystem extends SubsystemBase {

  /*-------------------------------- Private instance variables ---------------------------------*/
  private static AlgaeSubsystem mInstance;
  private PeriodicIO mPeriodicIO;

  public static AlgaeSubsystem getInstance() {
    if (mInstance == null) {
      mInstance = new AlgaeSubsystem();
    }
    return mInstance;
  }


  public enum IntakeState {
    NONE,
    STOW,
    DEALGAE,
    GROUND
  }

  public enum AlgaeState {
    EMPTY,
    HASALGAETOP,
    HASALGAEBOTTOM
  }

  private SparkMax mWristMotor;
  private final ProfiledPIDController mWristPIDController;
  private final ArmFeedforward mWristFeedForward;

  private boolean mPickedUpFromGround = false;

  private SparkMax mIntakeMotor;

  //private final REVThroughBoreEncoder mWristAbsEncoder = new REVThroughBoreEncoder(Constants.Algae.kWristEncoderId);

  public AlgaeSubsystem() {
    super("Algae");

    mPeriodicIO = new PeriodicIO();

    // WRIST
    mWristMotor = new SparkMax(Constants.Algae.kWristMotorId, MotorType.kBrushless);
    SparkMaxConfig wristConfig = new SparkMaxConfig();
    wristConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(Constants.Algae.kMaxWristCurrent)
        .inverted(false);

    mWristMotor.configure(
        wristConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    // Wrist PID
    mWristPIDController = new ProfiledPIDController(
        Constants.Algae.kWristP,
        Constants.Algae.kWristI,
        Constants.Algae.kWristD,
        new TrapezoidProfile.Constraints(
            Constants.Algae.kWristMaxVelocity,
            Constants.Algae.kWristMaxAcceleration));

    // Wrist Feedforward
    mWristFeedForward = new ArmFeedforward(
        Constants.Algae.kWristKS,
        Constants.Algae.kWristKG,
        Constants.Algae.kWristKV,
        Constants.Algae.kWristKA);

    // INTAKE
    mIntakeMotor = new SparkMax(Constants.Algae.kIntakeMotorId, MotorType.kBrushless);
    SparkMaxConfig intakeConfig = new SparkMaxConfig();

    intakeConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(Constants.Algae.kMaxIntakeCurrent)
        .inverted(true);

    mIntakeMotor.configure(
        intakeConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  }

  private static class PeriodicIO {
    double wrist_target_angle = 0.0;
    double wrist_voltage = 0.0;

    double wrist_power = 0;
    boolean is_wrist_pos_control = false;

    boolean is_intake_pos_control = false;

    double intake_power = 0.0;

    IntakeState state = IntakeState.STOW;
    AlgaeState algaeState = AlgaeState.EMPTY;
  }

  /*-------------------------------- Generic Subsystem Functions --------------------------------*/

  @Override
  public void periodic() {
    double pidCalc = mWristPIDController.calculate(getWristAngle(), mPeriodicIO.wrist_target_angle);
    double ffCalc = mWristFeedForward.calculate(Math.toRadians(getWristReferenceToHorizontal()),
        Math.toRadians(mWristPIDController.getSetpoint().velocity));

    mPeriodicIO.wrist_voltage = pidCalc + ffCalc;

    writePeriodicOutputs();
    outputTelemetry();
  }

  public void writePeriodicOutputs() {

    if (mPeriodicIO.is_wrist_pos_control) {
      mWristMotor.set(mPeriodicIO.wrist_voltage);
      mIntakeMotor.set(mPeriodicIO.intake_power);
    }
    else if (mPeriodicIO.is_intake_pos_control == false) {
      mIntakeMotor.set(mPeriodicIO.intake_power);
    }
    else {
      mWristMotor.set(mPeriodicIO.wrist_power);
    }

  }

  public void setAlgaeState(AlgaeState algaeState) {
    mPeriodicIO.algaeState = algaeState;
  }

  public AlgaeState getAlgaeState() {
    return mPeriodicIO.algaeState;
  }

  public void stop() {
    mPeriodicIO.wrist_voltage = 0.0;
    mPeriodicIO.wrist_target_angle = Constants.Algae.kStowAngle;

    mWristMotor.set(0.0);
    mIntakeMotor.set(0.0);
  }

  public void outputTelemetry() {
    SmartDashboard.putNumber("Wrist/Position", getWristAngle());
    SmartDashboard.putNumber("Wrist/Target", mPeriodicIO.wrist_target_angle);
    SmartDashboard.putNumber("Wrist/Current", mWristMotor.getOutputCurrent());
    SmartDashboard.putNumber("Wrist/Output", mWristMotor.getAppliedOutput());
    SmartDashboard.putNumber("Wrist/Voltage", mPeriodicIO.wrist_voltage);
    SmartDashboard.putNumber("Wrist/Velocity", mWristMotor.getEncoder().getVelocity());

    SmartDashboard.putNumber("Intake/Current", mIntakeMotor.getOutputCurrent());
    SmartDashboard.putNumber("Intake/Output", mIntakeMotor.getAppliedOutput());
    SmartDashboard.putNumber("Intake/Power", mPeriodicIO.intake_power);

    SmartDashboard.putString("AlgaeSub/Intake/State", mPeriodicIO.state.name());
    SmartDashboard.putString("AlgaeSub/Algae/State", mPeriodicIO.algaeState.name());

    SmartDashboard.putBoolean("AlgaeSub/Intake/FromGround", mPickedUpFromGround);

    SmartDashboard.putString("Telop/Algae/State", mPeriodicIO.algaeState.name());
    SmartDashboard.putBoolean("Telop/Algae/WristAtTargetPos", isWristAtTargetAngle());


  }

  public void reset() {
  }

  /*---------------------------------- Custom Public Functions ----------------------------------*/

  public void stow() {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.is_intake_pos_control = true;

    mPeriodicIO.wrist_target_angle = Constants.Algae.kStowAngle;

    mPeriodicIO.state = IntakeState.STOW;
    // mPeriodicIO.intake_power = 0.0;
  }

  public void setWristPower(double power) {
    mPeriodicIO.is_wrist_pos_control = false;
    mPeriodicIO.wrist_power = power;
  }

  public void setIntakePower(double power) {
    mPeriodicIO.is_intake_pos_control = false;
    mPeriodicIO.intake_power = power;
  }

  public void grabAlgae() {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.is_intake_pos_control = true;
    mPeriodicIO.wrist_target_angle = Constants.Algae.kReefWristAngle;
    mPeriodicIO.intake_power = Constants.Algae.kReefIntakeSpeed;

    mPeriodicIO.state = IntakeState.DEALGAE;
  }

  public void score() {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.is_intake_pos_control = true;


    if (mPeriodicIO.state == IntakeState.GROUND) {
      mPeriodicIO.intake_power = -Constants.Algae.kIntakeShootSpeed;
    } else {
      mPeriodicIO.intake_power = Constants.Algae.kIntakeShootSpeed;
    }
  }

  public void shootAlgae() {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.is_intake_pos_control = true;

    if (mPickedUpFromGround) {
      mPeriodicIO.wrist_target_angle = Constants.Algae.kShootWristAngleBottom;
      mPeriodicIO.intake_power = -Constants.Algae.kIntakeShootSpeed;
    } else {
      mPeriodicIO.wrist_target_angle = Constants.Algae.kShootWristAngleTop;
      mPeriodicIO.intake_power = Constants.Algae.kIntakeShootSpeed;
    }
  }

  public void groundIntake() {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.is_intake_pos_control = true;


    mPeriodicIO.wrist_target_angle = Constants.Algae.kGroundWristAngle;
    mPeriodicIO.intake_power = Constants.Algae.kGroundIntakeSpeed;

    mPeriodicIO.state = IntakeState.GROUND;
  }

  public boolean isWristAtTargetAngle() {
    return -Math.abs(mWristMotor.getEncoder().getPosition() - mPeriodicIO.wrist_target_angle) < Constants.Algae.kWristAngleTolerance;
  }

  public void stopIntake() {
    mPeriodicIO.is_intake_pos_control = true;
    mPeriodicIO.intake_power = 0.0;
  }

  public double getIntakeCurrent() {
    return mIntakeMotor.getOutputCurrent();
  }

  public void pickupAlgaeFromReef() {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.is_intake_pos_control = true;

    mPeriodicIO.wrist_target_angle = Constants.Algae.kReefWristAngle;
    mPeriodicIO.intake_power = Constants.Algae.kReefIntakeSpeed;

    mPickedUpFromGround = false;
  }

  public void setWristTargetAngle(double targetAngle) {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.wrist_target_angle = targetAngle;
  }

  public void pickupAlgaeFromGround() {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.is_intake_pos_control = true;

    mPeriodicIO.wrist_target_angle = Constants.Algae.kGroundWristAngle;
    mPeriodicIO.intake_power = Constants.Algae.kGroundIntakeSpeed;

    mPickedUpFromGround = true;
  }

  public void stopAlgae() {
    mPeriodicIO.is_wrist_pos_control = true;
    mPeriodicIO.is_intake_pos_control = true;


    mPeriodicIO.intake_power = 0.0;
    mPeriodicIO.wrist_target_angle = Constants.Algae.kStowAngle;
  }

  /*---------------------------------- Custom Private Functions ---------------------------------*/

  public double getWristAngle() {
    return 360 * ((mWristMotor.getEncoder().getPosition() / Constants.Algae.kGearRatio));
  }

  public double getWristReferenceToHorizontal() {
    return getWristAngle() - Constants.Algae.kWristOffset;
  }

  public IntakeState getState() {
    return mPeriodicIO.state;
  }

  
}