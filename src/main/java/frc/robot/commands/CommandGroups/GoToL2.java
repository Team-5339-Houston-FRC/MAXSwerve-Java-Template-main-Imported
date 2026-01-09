package frc.robot.commands.CommandGroups;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.ElevatorSubsystem.ElevatorState;
import frc.robot.subsystems.LinearSlideSubsystem;
import frc.robot.subsystems.LinearSlideSubsystem.SlideState;
import frc.robot.subsystems.AlgaeSubsystem;
import frc.robot.subsystems.CoralSubsystem;
import frc.robot.Constants;
import frc.robot.commands.BaseCommands.AlgaeSetWristAngleCommand;
import frc.robot.commands.BaseCommands.ElevatorToPositionCommand;
import frc.robot.commands.BaseCommands.LinearSlideToPositionCommand;

public class GoToL2 extends SequentialCommandGroup {
    public GoToL2(ElevatorSubsystem elevatorSubsystem, AlgaeSubsystem algaeSubsystem, CoralSubsystem coralSubsystem,
            LinearSlideSubsystem linearSlideSubsystem) {
        addCommands(
                new ParallelCommandGroup(
                        new ElevatorToPositionCommand(elevatorSubsystem, coralSubsystem, ElevatorState.L2),
                        new LinearSlideToPositionCommand(linearSlideSubsystem, SlideState.Front),
                        new AlgaeSetWristAngleCommand(algaeSubsystem, Constants.Algae.kStowAngle)));
    }
}