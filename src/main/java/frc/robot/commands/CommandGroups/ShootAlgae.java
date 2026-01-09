package frc.robot.commands.CommandGroups;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.ElevatorSubsystem.ElevatorState;
import frc.robot.subsystems.LinearSlideSubsystem;
import frc.robot.subsystems.LinearSlideSubsystem.SlideState;
import frc.robot.subsystems.AlgaeSubsystem;
import frc.robot.subsystems.CoralSubsystem;
import frc.robot.commands.BaseCommands.AlgaeShootCommand;
import frc.robot.commands.BaseCommands.ElevatorToPositionCommand;
import frc.robot.commands.BaseCommands.LinearSlideToPositionCommand;

public class ShootAlgae extends SequentialCommandGroup {
    public ShootAlgae(ElevatorSubsystem elevatorSubsystem, AlgaeSubsystem algaeSubsystem, CoralSubsystem coralSubsystem,
            LinearSlideSubsystem linearSlideSubsystem) {
        addCommands(
                new ParallelCommandGroup(
                        new ElevatorToPositionCommand(elevatorSubsystem, coralSubsystem, ElevatorState.ASHOOT),
                        new LinearSlideToPositionCommand(linearSlideSubsystem, SlideState.Front)),

                new AlgaeShootCommand(algaeSubsystem));
    }
}