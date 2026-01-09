// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.BaseCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.LinearSlideSubsystem;
import frc.robot.subsystems.LinearSlideSubsystem.SlideState;

public class LinearSlideToPositionCommand extends Command {
    private final LinearSlideSubsystem m_linearSlideSubsystem;
    private final SlideState mPosition;

    public LinearSlideToPositionCommand(LinearSlideSubsystem slideSubsystem, SlideState position) {
        m_linearSlideSubsystem = slideSubsystem;
        mPosition = position;
        addRequirements(slideSubsystem);
    }

    @Override
    public void initialize() {
        m_linearSlideSubsystem.goToSlidePosition(mPosition);
    }

    @Override
    public boolean isFinished() {
        return m_linearSlideSubsystem.isSlideAtTargetPosition();
    }
}
