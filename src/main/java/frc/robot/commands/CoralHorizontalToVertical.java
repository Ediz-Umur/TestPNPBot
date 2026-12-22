package frc.robot.commands;

import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.EndEffector;

public class CoralHorizontalToVertical extends Command{
    
    EndEffector endEffector = Constants.endEffector;

    private boolean pullCoralIn = false;
    private boolean pullSent = true;

    public CoralHorizontalToVertical(){
        addRequirements(endEffector);
    }

    @Override
    public void initialize(){
        pullCoralIn = false;
        pullSent = true;

        endEffector.setSideRollerVelocity(Constants.sEndEffector.gRollerVelocity, MotorAlignmentValue.Aligned);
    }

    @Override
    public void execute(){
        if(!pullCoralIn && !endEffector.getLeftCANRangeDetected()){
            pullCoralIn = true;
        } else if (pullCoralIn && pullSent){
            pullSent = false;
            endEffector.setSideRollerVelocity(Constants.sEndEffector.gRollerVelocity, MotorAlignmentValue.Opposed);
        }
    }

    @Override
    public boolean isFinished(){
        return (endEffector.getBottomCANRangeDetected() &&
                endEffector.getTopCANRangeDetected() &&
                !endEffector.getLeftCANRangeDetected() &&
                !endEffector.getRightCANRangeDetected());
    }

    @Override
    public void end(boolean interrupted){
        endEffector.stopLeftRoller();
        endEffector.stopRightRoller();
    }
}
