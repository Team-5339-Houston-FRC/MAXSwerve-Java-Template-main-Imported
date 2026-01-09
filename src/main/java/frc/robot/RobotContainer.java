// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.driveSpeed;
import frc.robot.commands.BaseCommands.ShootCoral;
import frc.robot.commands.CommandGroups.GoToL1;
import frc.robot.commands.CommandGroups.GoToL2;
import frc.robot.commands.CommandGroups.GoToL3;
import frc.robot.commands.CommandGroups.GoToL4;
import frc.robot.commands.CommandGroups.GrabA1Algae;
import frc.robot.commands.CommandGroups.GrabA2Algae;
import frc.robot.commands.CommandGroups.GrabGroundAlgae;
import frc.robot.commands.CommandGroups.ShootAlgae;
import frc.robot.commands.CommandGroups.SpitAlgae;
import frc.robot.commands.CommandGroups.StowAndGo;
import frc.robot.commands.CommandGroups.StowAndIntake;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.LinearSlideSubsystem;
// import frc.robot.subsystems.Limelight;
import frc.robot.subsystems.AlgaeSubsystem;
import frc.robot.subsystems.CoralSubsystem;
import frc.robot.subsystems.PDH;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot
 * (including subsystems, commands, and button mappings) should be declared
 * here.
 */
public class RobotContainer {
	// The robot's subsystems
	private final DriveSubsystem m_robotDrive = new DriveSubsystem();
	private final CoralSubsystem m_CoralSubsystem = new CoralSubsystem();
	private final ElevatorSubsystem m_ElevatorSubsystem = new ElevatorSubsystem();
	private final LinearSlideSubsystem m_linearSlideSubsystem = new LinearSlideSubsystem();
	private final AlgaeSubsystem m_AlgaeSubsystem = new AlgaeSubsystem();
	// private final Limelight m_limelight = new Limelight();
	// private final cameraUpdateOdometry m_CameraUpdateOdometry = new
	// cameraUpateOdometry();
	@SuppressWarnings("unused")
	private final PDH m_pdhSubsystem = new PDH();
	// The driver's main controller. Used for driving the robot.
	XboxController m_driverController = new XboxController(0);

	// The driver's elevator controller. Used for controlling the elevator.
	Joystick m_liftController = new Joystick(1);

	// AutoFactory
	private final AutoFactory autoFactory;
	private final AutoChooser autoChooser;

	/**
	 * The container for the robot. Contains subsystems, OI devices, and commands.
	 */
	public RobotContainer() {
		m_robotDrive.zeroAndReset();
		
		// Configure the button bindings
		configureButtonBindings();

		// Configure default commands
		m_robotDrive.setDefaultCommand(
				// The left stick controls translation of the robot.
				// Turning is controlled by the X axis of the right stick.
				new RunCommand(
						() -> m_robotDrive.drive(
								-MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband) * Constants.driveMultiplyer,
								-MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband) * Constants.driveMultiplyer,
								-MathUtil.applyDeadband(m_driverController.getRightX(), OIConstants.kDriveDeadband) * Constants.driveMultiplyer,
								true),
						m_robotDrive));

	
		/* m_ElevatorSubsystem.setDefaultCommand(
				new RunCommand(
						() -> m_ElevatorSubsystem.setElevatorPower(m_liftController.getY() * .3),
						m_ElevatorSubsystem));
		m_linearSlideSubsystem.setDefaultCommand(
				new RunCommand(
						() -> m_linearSlideSubsystem.setSlidePower(m_liftController.getThrottle() * -.3),
						m_linearSlideSubsystem)); */

		autoFactory = new AutoFactory(
				m_robotDrive::getPose, // A function that returns the current robot pose
				m_robotDrive::resetOdometry, // A function that resets the current robot pose to the provided Pose2d
				m_robotDrive::followTrajectory, // The drive subsystem trajectory follower
				false, // If alliance flipping should be enabled
				m_robotDrive // The drive subsystem
		);

		// Create the auto chooser
		autoChooser = new AutoChooser();

		// Add options to the chooser
		autoChooser.addRoutine("startInRed", this::startInRed);
		autoChooser.addRoutine("startMidRed", this::startMidRed);
		autoChooser.addRoutine("startOutRed", this::startOutRed);
		autoChooser.addRoutine("scoreLowRed", this::scoreLowRed);
		autoChooser.addRoutine("startInBlue", this::startInBlue);
		autoChooser.addRoutine("startMidBlue", this::startMidBlue);
		autoChooser.addRoutine("startOutBlue", this::startOutBlue);
		autoChooser.addRoutine("scoreLowBlue", this::scoreLowBlue);

		// Put the auto chooser on the dashboard
		SmartDashboard.putData("Auto Select", autoChooser);

		// Schedule the selected auto during the autonomous period
		RobotModeTriggers.autonomous().whileTrue(autoChooser.selectedCommandScheduler());
	}

	/**
	 * Use this method to define your button->command mappings. Buttons can be
	 * created by
	 * instantiating a {@link edu.wpi.first.wpilibj.GenericHID GenericHID} or one of
	 * its
	 * subclasses ({@link
	 * edu.wpi.first.wpilibj.Joystick} or {@link Joystick}), and then calling
	 * passing it to a
	 * {@link JoystickButton}.
	 */
	private void configureButtonBindings() {

		new JoystickButton(m_driverController, 6).whileTrue(new driveSpeed());

		new JoystickButton(m_driverController, 8)
				.whileTrue(new RunCommand(() -> m_robotDrive.zeroAndReset(), m_robotDrive));

		new JoystickButton(m_liftController, 1)
				.whileTrue(new ShootCoral(m_CoralSubsystem, m_ElevatorSubsystem));

		new JoystickButton(m_liftController, 5)
				.whileTrue(new GrabGroundAlgae(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem,
						m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 6)
				.whileTrue(new GrabA1Algae(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem,
						m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 3)
				.whileTrue(new GrabA2Algae(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem,
						m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 4)
				.whileTrue(new ShootAlgae(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem,
						m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 7)
				.whileTrue(
						new StowAndGo(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem));

		new JoystickButton(m_driverController, 7)
				.whileTrue(
						new StowAndGo(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 8)
				.whileTrue(new StowAndIntake(m_ElevatorSubsystem, m_CoralSubsystem, m_AlgaeSubsystem,
						m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 9)
				.whileTrue(new GoToL1(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem));

				new JoystickButton(m_liftController, 10)
				.whileTrue(new GoToL2(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 10)
				.whileTrue(new GoToL2(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 11)
				.whileTrue(new GoToL3(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 12)
				.whileTrue(new GoToL4(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem));

		new JoystickButton(m_liftController, 2)
				.whileTrue(new SpitAlgae(m_AlgaeSubsystem));
	}

	public AutoRoutine startInRed() {
		m_robotDrive.zeroAndReset();
		AutoRoutine routine = autoFactory.newRoutine("startInRed");

		// Load the routine's trajectories
		AutoTrajectory driveToMiddle = routine.trajectory("startInRed");

		// When the routine begins, reset odometry and start the first trajectory (1)
		routine.active().onTrue(
				Commands.sequence(
						driveToMiddle.resetOdometry(),
						driveToMiddle.cmd()));

		return routine;
	}

	public AutoRoutine startMidRed() {
		m_robotDrive.zeroAndReset();
		AutoRoutine routine = autoFactory.newRoutine("startMidRed");

		// Load the routine's trajectories
		AutoTrajectory driveToMiddle = routine.trajectory("startMidRed");

		// When the routine begins, reset odometry and start the first trajectory (1)
		routine.active().onTrue(
				Commands.sequence(
						driveToMiddle.resetOdometry(),
						driveToMiddle.cmd()));

		return routine;
	}

	public AutoRoutine startOutRed() {
		m_robotDrive.zeroAndReset();
		AutoRoutine routine = autoFactory.newRoutine("startOutRed");

		// Load the routine's trajectories
		AutoTrajectory driveToMiddle = routine.trajectory("startOutRed");

		// When the routine begins, reset odometry and start the first trajectory (1)
		routine.active().onTrue(
				Commands.sequence(
						driveToMiddle.resetOdometry(),
						driveToMiddle.cmd()));

		return routine;
	}

	public AutoRoutine startInBlue() {
		m_robotDrive.zeroAndReset();
		AutoRoutine routine = autoFactory.newRoutine("startInBlue");

		// Load the routine's trajectories
		AutoTrajectory driveToMiddle = routine.trajectory("startInBlue");

		// When the routine begins, reset odometry and start the first trajectory (1)
		routine.active().onTrue(
				Commands.sequence(
						driveToMiddle.resetOdometry(),
						driveToMiddle.cmd()));

		return routine;
	}

	public AutoRoutine startMidBlue() {
		m_robotDrive.zeroAndReset();
		AutoRoutine routine = autoFactory.newRoutine("startMidBlue");

		// Load the routine's trajectories
		AutoTrajectory driveToMiddle = routine.trajectory("startMidBlue");

		// When the routine begins, reset odometry and start the first trajectory (1)
		routine.active().onTrue(
				Commands.sequence(
						driveToMiddle.resetOdometry(),
						driveToMiddle.cmd()));

		return routine;
	}

	public AutoRoutine startOutBlue() {
		m_robotDrive.zeroAndReset();
		AutoRoutine routine = autoFactory.newRoutine("startOutBlue");

		// Load the routine's trajectories
		AutoTrajectory driveToMiddle = routine.trajectory("startOutBlue");

		// When the routine begins, reset odometry and start the first trajectory (1)
		routine.active().onTrue(
				Commands.sequence(
						driveToMiddle.resetOdometry(),
						driveToMiddle.cmd()));

		return routine;
	}

	public AutoRoutine scoreLowBlue() {
		m_robotDrive.zeroAndReset();
		AutoRoutine routine = autoFactory.newRoutine("scoreLowBlue");

		// Load the routine's trajectories
		AutoTrajectory driveToMiddle = routine.trajectory("scoreLowBlue");

		// When the routine begins, reset odometry and start the first trajectory (1)
		routine.active().onTrue(
				Commands.sequence(
						driveToMiddle.resetOdometry(),
						driveToMiddle.cmd(),
						new GoToL1(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem),
						new ShootCoral(m_CoralSubsystem, m_ElevatorSubsystem)
						));
		return routine;
	}

	public AutoRoutine scoreLowRed() {
		m_robotDrive.zeroAndReset();
		AutoRoutine routine = autoFactory.newRoutine("scoreLowRed");

		// Load the routine's trajectories
		AutoTrajectory driveToMiddle = routine.trajectory("scoreLowRed");
	
		// When the routine begins, reset odometry and start the first trajectory (1)
		routine.active().onTrue(
				Commands.sequence(
						driveToMiddle.resetOdometry(),
						driveToMiddle.cmd(),
						new GoToL1(m_ElevatorSubsystem, m_AlgaeSubsystem, m_CoralSubsystem, m_linearSlideSubsystem),
						new ShootCoral(m_CoralSubsystem, m_ElevatorSubsystem)
						));
		return routine;
	}
}