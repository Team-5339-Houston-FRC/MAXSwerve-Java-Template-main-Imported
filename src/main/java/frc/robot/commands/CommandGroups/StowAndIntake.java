// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.CommandGroups;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Constants;
import frc.robot.commands.BaseCommands.AlgaeSetWristAngleCommand;
import frc.robot.commands.BaseCommands.ElevatorToPositionCommand;
import frc.robot.commands.BaseCommands.IntakeCoralAndIndex;
import frc.robot.commands.BaseCommands.LinearSlideToPositionCommand;
import frc.robot.subsystems.AlgaeSubsystem;
import frc.robot.subsystems.CoralSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.ElevatorSubsystem.ElevatorState;
import frc.robot.subsystems.LinearSlideSubsystem;
import frc.robot.subsystems.LinearSlideSubsystem.SlideState;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class StowAndIntake extends SequentialCommandGroup {
  /** Creates a new StowAndIntake. */
  public StowAndIntake(ElevatorSubsystem pElevatorSubsystem, CoralSubsystem pCoralSubsystem,
      AlgaeSubsystem pAlgaeSubsystem, LinearSlideSubsystem pLinearSlideSubsystem) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
        new ParallelCommandGroup(new ElevatorToPositionCommand(pElevatorSubsystem, pCoralSubsystem, ElevatorState.STOW),
            new LinearSlideToPositionCommand(pLinearSlideSubsystem, SlideState.Back),
            new AlgaeSetWristAngleCommand(pAlgaeSubsystem, Constants.Algae.kStowAngle)),

        new IntakeCoralAndIndex(pCoralSubsystem));
  }
}
