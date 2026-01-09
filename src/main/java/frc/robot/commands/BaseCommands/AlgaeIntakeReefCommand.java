package frc.robot.commands.BaseCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AlgaeSubsystem;
import frc.robot.subsystems.AlgaeSubsystem.AlgaeState;

public class AlgaeIntakeReefCommand extends Command {
    private final AlgaeSubsystem m_AlgaeSubsystem;
    private final double mCurrentLimit;
    private final int mDebouncePeriod;
    private int mDebounceCounter;

    public AlgaeIntakeReefCommand(AlgaeSubsystem algaeSubsystem, double currentLimit) {
        m_AlgaeSubsystem = algaeSubsystem;
        mCurrentLimit = currentLimit;
        mDebouncePeriod = 50;
        mDebounceCounter = 0;
        addRequirements(m_AlgaeSubsystem);
    }

    @Override
    public void initialize() {
        m_AlgaeSubsystem.pickupAlgaeFromReef();
    }

    @Override
    public void execute() {
        if (m_AlgaeSubsystem.getIntakeCurrent() > mCurrentLimit) {
            mDebounceCounter++;
        } else {
            mDebounceCounter = 0;
        }

        if (mDebounceCounter >= mDebouncePeriod) {
            m_AlgaeSubsystem.stopIntake();
            m_AlgaeSubsystem.setAlgaeState(AlgaeState.HASALGAETOP);
        }
    }

    @Override
    public boolean isFinished() {
        return mDebounceCounter >= mDebouncePeriod;
    }

    @Override
    public void end(boolean interrupted) {
        m_AlgaeSubsystem.stopIntake();
    }
}