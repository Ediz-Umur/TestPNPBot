package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Arm;

public class MoveArm extends Command{
    
    private Arm arm = Constants.arm;

    private double targetPivotRotation;
    private double targetElevatorExtension;
    private double targetWristRotation;

    public MoveArm(double PivotRotation, double armExtensionAmount, double WristRotation){
        targetPivotRotation = PivotRotation;
        targetElevatorExtension = armExtensionAmount;
        targetWristRotation = WristRotation;
        addRequirements(arm);
    }

    @Override
    public void initialize(){
        arm.setPivotRotation(targetPivotRotation);
        arm.setWristRotation(targetWristRotation);
        if(targetElevatorExtension == 0) arm.setElevatorDistance(targetElevatorExtension, 1);
        else arm.setElevatorDistance(targetElevatorExtension, 0);
    }

    @Override
    public boolean isFinished(){
        return
        Math.abs(arm.getPivotRotation() - targetPivotRotation) < Constants.sArm.tPivot &&
        Math.abs(arm.getElevatorDistance() - targetElevatorExtension) < Constants.sArm.tElevator &&
        Math.abs(arm.getWristRotation() - targetWristRotation) < Constants.sArm.tWrist;
    }
   
    @Override
    public void end(boolean isInterrupted){
        arm.stopPivot();
        arm.stopElevator();
        arm.stopWrist();
    }
}
