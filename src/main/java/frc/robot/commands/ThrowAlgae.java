package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.EndEffector;

public class ThrowAlgae extends Command{
    
    private EndEffector endEffector = Constants.endEffector;

    public ThrowAlgae(){
        addRequirements(endEffector);
    }

    @Override
    public void initialize(){
        endEffector.setAlgaeVelocity(-Constants.sEndEffector.gAlgaeVelocity);
    }

    @Override
    public void end(boolean interrupted){
        endEffector.stopAlgaeMotor();
    }
}
