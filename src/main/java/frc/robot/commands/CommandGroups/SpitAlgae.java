package frc.robot.commands.CommandGroups;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.AlgaeSubsystem;
import frc.robot.commands.BaseCommands.AlgaeShootCommand;

public class SpitAlgae extends SequentialCommandGroup {
    public SpitAlgae(AlgaeSubsystem algaeSubsystem) {
        addCommands(
                new AlgaeShootCommand(algaeSubsystem));
    }
}