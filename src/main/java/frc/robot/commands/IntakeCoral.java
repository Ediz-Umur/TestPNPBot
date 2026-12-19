package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Intake;

public class IntakeCoral extends Command{
    
    private Intake intake = Constants.intake;
    
    public IntakeCoral(){
        addRequirements(intake);
    }

    @Override
    public void initialize(){
        intake.setAlgaeVelocity(Constants.sIntake.gRollerVelocity);
    }

    @Override
    public boolean isFinished(){
        return(
            !intake.getLeftCANRangeDetected() &&
            !intake.getRightCANRangeDetected() &&
            intake.getTopCANRangeDetected() &&
            intake.getBottomCANRangeDetected()
        );
    }

    @Override
    public void end(boolean interrupted){
        intake.stopLeftRoller();
        intake.stopRightRoller();
    }

}
