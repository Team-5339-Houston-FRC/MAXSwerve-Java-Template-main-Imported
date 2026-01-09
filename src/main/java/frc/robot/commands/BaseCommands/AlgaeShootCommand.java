package frc.robot.commands.BaseCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.AlgaeSubsystem;
import frc.robot.subsystems.AlgaeSubsystem.AlgaeState;

public class AlgaeShootCommand extends Command {
    private final AlgaeSubsystem m_AlgaeSubsystem;
    private final double mDuration;
    private final Timer mTimer;

    public AlgaeShootCommand(AlgaeSubsystem algaeSubsystem) {
        m_AlgaeSubsystem = algaeSubsystem;
        mDuration = 2;
        mTimer = new Timer();
        addRequirements(m_AlgaeSubsystem);
    }

    @Override
    public void initialize() {
        m_AlgaeSubsystem.shootAlgae();
        mTimer.reset();
        mTimer.start();
    }

    @Override
    public void execute() {
        // No additional logic needed for execution
    }

    @Override
    public boolean isFinished() {
        m_AlgaeSubsystem.setAlgaeState(AlgaeState.EMPTY);
        return mTimer.hasElapsed(mDuration);
    }

    @Override
    public void end(boolean interrupted) {
        m_AlgaeSubsystem.stopIntake();
        mTimer.stop();
    }
}