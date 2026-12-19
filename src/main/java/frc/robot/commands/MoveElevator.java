package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Elevator;

public class MoveElevator extends Command{
    
    private Elevator elevator = Constants.elevator;

    private double targetPivotRotation;
    private double targetElevatorExtension;
    private double targetWristRotation;

    public MoveElevator(double PivotRotation, double ElevatorExtensionAmount, double WristRotation){
        targetPivotRotation = PivotRotation;
        targetElevatorExtension = ElevatorExtensionAmount;
        targetWristRotation = WristRotation;
        addRequirements(elevator);
    }

    @Override
    public void initialize(){
        elevator.setPivotRotation(targetPivotRotation);
        elevator.setExtensionDistance(targetElevatorExtension);
        elevator.setWristRotation(targetWristRotation);
    }

    @Override
    public boolean isFinished(){
        return
        Math.abs(elevator.getPivotRotation() - targetPivotRotation) < Constants.sElevator.tPivot &&
        Math.abs(elevator.getExtensionDistance() - targetElevatorExtension) < Constants.sElevator.tExtension &&
        Math.abs(elevator.getWristRotation() - targetWristRotation) < Constants.sElevator.tWrist;
    }
   
    @Override
    public void end(boolean isInterrupted){
        elevator.stopPivot();
        elevator.stopExtension();
        elevator.stopWrist();
    }
}
