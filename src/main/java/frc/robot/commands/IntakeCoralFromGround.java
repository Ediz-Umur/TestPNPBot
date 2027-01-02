package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.EndEffector;

public class IntakeCoralFromGround extends Command{
    
    private Arm arm = Constants.arm;
    private EndEffector endEffector = Constants.endEffector;
    
    public IntakeCoralFromGround(){
        addRequirements(arm, endEffector);
    }

    @Override
    public void initialize(){
        arm.setPivotRotation(Constants.sArm.gPivotGround);
        arm.setElevatorDistance(Constants.sArm.gElevatorGround, 1);
        arm.setWristRotation(Constants.sArm.gWristGround);

        endEffector.setAlgaeVelocity(Constants.sEndEffector.gAlgaeVelocity);
    }

    @Override
    public boolean isFinished(){
        return endEffector.getBottomCANRangeDetected();
    }

    @Override
    public void end(boolean interrupted){
        endEffector.stopAlgaeMotor();
    }
}
