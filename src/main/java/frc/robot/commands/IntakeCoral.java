package frc.robot.commands;

import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.EndEffector;

public class IntakeCoral extends Command{
    
    private EndEffector endEffector = Constants.endEffector;
    
    public IntakeCoral(){
        addRequirements(endEffector);
    }

    @Override
    public void initialize(){
        endEffector.setSideRollerVelocity(Constants.sEndEffector.gRollerVelocity,MotorAlignmentValue.Opposed);
    }

    @Override
    public boolean isFinished(){
        return(
            !endEffector.getLeftCANRangeDetected() &&
            !endEffector.getRightCANRangeDetected() &&
            endEffector.getTopCANRangeDetected() &&
            endEffector.getBottomCANRangeDetected()
        );
    }

    @Override
    public void end(boolean interrupted){
        endEffector.stopLeftRoller();
        endEffector.stopRightRoller();
    }
}