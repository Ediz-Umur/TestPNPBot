package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Intake;

public class IntakeAlgae extends Command{
    
    private Intake intake = Constants.intake;

    public IntakeAlgae(){
        addRequirements(intake);
    }

    @Override
    public void initialize(){
        intake.setAlgaeVelocity(Constants.sIntake.gAlgaeVelocity);
    }

    @Override
    public void end(boolean interrupted){
        intake.stopAlgaeMotor();
    }
}
