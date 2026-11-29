package org.stealthrobotics.library.commands;

import static com.arcrobotics.ftclib.command.CommandGroupBase.requireUngrouped;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandBase;

import java.util.function.BooleanSupplier;

/**
 * A command that runs another command repeatedly, restarting when it ends, as
 * long as the repeat condition is met, or until this command is interrupted.
 * <p>
 * This Command is largely copied from FTCLib's RepeatCommand
 */
public class RepeatWhileCommand extends CommandBase {
    private final Command m_command;
    private final BooleanSupplier m_repeatCondition;

    /**
     * Creates a new RepeatWhileCommand. Will run another command repeatedly, as long
     * as the repeat condition is satisfied.
     *
     * @param condition the condition for the command to repeat
     * @param command the command to run repeatedly
     */
    public RepeatWhileCommand(BooleanSupplier condition, Command command) {
        requireUngrouped(command);
        m_command = command;
        m_repeatCondition = condition;
        m_requirements.addAll(command.getRequirements());
    }

    @Override
    public void initialize() {
        m_command.initialize();
    }

    @Override
    public void execute() {
        m_command.execute();
        if(m_command.isFinished() && m_repeatCondition.getAsBoolean()) {
            // restart command
            m_command.end(false);
            m_command.initialize();
        }
    }

    @Override
    public boolean isFinished(){
        return m_command.isFinished() && !m_repeatCondition.getAsBoolean();
    }

    @Override
    public void end(boolean interrupted) {
        m_command.end(interrupted);
    }

    @Override
    public boolean runsWhenDisabled() {
        return m_command.runsWhenDisabled();
    }
}
