package frc.robot.commands.BaseCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AlgaeSubsystem;

public class AlgaeSetWristAngleCommand extends Command {
    private final AlgaeSubsystem m_AlgaeSubsystem;
    double m_WristTargetAngle;

    public AlgaeSetWristAngleCommand(AlgaeSubsystem algaeSubsystem, double wristTargetAngle) {
        m_AlgaeSubsystem = algaeSubsystem;
        m_WristTargetAngle = wristTargetAngle;
        addRequirements(m_AlgaeSubsystem);
    }

    @Override
    public void initialize() {
        m_AlgaeSubsystem.setWristTargetAngle(m_WristTargetAngle);;
    }

    @Override
    public void execute() {
        // No additional logic needed for execution
    }

    @Override
    public boolean isFinished() {
        return m_AlgaeSubsystem.isWristAtTargetAngle();
    }

    @Override
    public void end(boolean interrupted) {

    }
}