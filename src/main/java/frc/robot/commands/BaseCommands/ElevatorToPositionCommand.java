// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.BaseCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CoralSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.ElevatorSubsystem.ElevatorState;

public class ElevatorToPositionCommand extends Command {
    private final ElevatorSubsystem m_ElevatorSubsystem;
    private final CoralSubsystem m_CoralSubsystem;
    private final ElevatorState mPosition;

    public ElevatorToPositionCommand(ElevatorSubsystem elevatorSubsystem, CoralSubsystem coralSubsystem, ElevatorState position) {
        m_ElevatorSubsystem = elevatorSubsystem;
        m_CoralSubsystem = coralSubsystem;
        mPosition = position;
        addRequirements(m_ElevatorSubsystem, m_CoralSubsystem);
    }

    @Override
    public void initialize() {
        if (m_CoralSubsystem.isCoralSafeForElevator()) {
            m_ElevatorSubsystem.goToElevatorPosition(mPosition);
        }
    }

    @Override
    public boolean isFinished() {
        if (m_CoralSubsystem.isCoralSafeForElevator() == false){
            return true;
        }
        else
        {
            return m_ElevatorSubsystem.isElevatorAtTargetPosition();
        }
    }
}
