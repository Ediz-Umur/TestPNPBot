package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.fasterxml.jackson.databind.ser.std.CalendarSerializer;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Intake extends SubsystemBase{
    //Motors
    private TalonFX m_Algae = new TalonFX(Constants.sIntake.dAlgaeRoller);
    private TalonFX m_LeftRoller = new TalonFX(Constants.sIntake.dLeftRoller);
    private TalonFX m_RightRoller = new TalonFX(Constants.sIntake.dRightRoller);

    //Motor Configurations
    private TalonFXConfiguration m_AlgaeCNF = new TalonFXConfiguration();
    private TalonFXConfiguration m_RollerCNF = new TalonFXConfiguration();

    private Slot0Configs m_AlgaePID = m_AlgaeCNF.Slot0;
    private Slot0Configs m_RollerPID = m_RollerCNF.Slot0;

    //CANRanges
    private CANrange m_TopCANRange = new CANrange(Constants.sIntake.dTopCANRange);
    private CANrange m_LeftCANRange = new CANrange(Constants.sIntake.dLeftCANRange);
    private CANrange m_RightCANRange = new CANrange(Constants.sIntake.dRightCANRange);
    private CANrange m_BottomCANRange = new CANrange(Constants.sIntake.dBottomCANRange);

    //CANRange Configurations
    private CANrangeConfiguration m_LRCANRangeCNF = new CANrangeConfiguration();
    private CANrangeConfiguration m_TBCANRangeCNF = new CANrangeConfiguration();

    public Intake(){

        //CANRange Configs
        m_TBCANRangeCNF.ProximityParams.MinSignalStrengthForValidMeasurement = Constants.sIntake.rTBMinimumStrength;
        m_TBCANRangeCNF.ProximityParams.ProximityThreshold = Constants.sIntake.rTBDistanceThreshold;

        m_LRCANRangeCNF.ProximityParams.MinSignalStrengthForValidMeasurement = Constants.sIntake.rLRMinimumStrength;
        m_LRCANRangeCNF.ProximityParams.ProximityThreshold = Constants.sIntake.rLRDistanceThreshold;

        //Setting up PID values
        m_AlgaeCNF.Slot0.kS = Constants.sIntake.pAlgaeS;
        m_AlgaeCNF.Slot0.kA = Constants.sIntake.pAlgaeA;
        m_AlgaeCNF.Slot0.kV = Constants.sIntake.pAlgaeV;
        m_AlgaeCNF.Slot0.kG = Constants.sIntake.pAlgaeG;
        m_AlgaeCNF.Slot0.kP = Constants.sIntake.pAlgaeP;
        m_AlgaeCNF.Slot0.kI = Constants.sIntake.pAlgaeI;
        m_AlgaeCNF.Slot0.kD = Constants.sIntake.pAlgaeD;

        m_RollerCNF.Slot0.kS = Constants.sIntake.pRollerS;
        m_RollerCNF.Slot0.kA = Constants.sIntake.pRollerA;
        m_RollerCNF.Slot0.kV = Constants.sIntake.pRollerV;
        m_RollerCNF.Slot0.kG = Constants.sIntake.pRollerG;
        m_RollerCNF.Slot0.kP = Constants.sIntake.pRollerP;
        m_RollerCNF.Slot0.kI = Constants.sIntake.pRollerI;
        m_RollerCNF.Slot0.kD = Constants.sIntake.pRollerD;

        //Applying configs
        m_Algae.getConfigurator().apply(m_AlgaeCNF);
        m_LeftRoller.getConfigurator().apply(m_RollerCNF);
        m_RightRoller.getConfigurator().apply(m_RollerCNF);

        m_LeftCANRange.getConfigurator().apply(m_LRCANRangeCNF);
        m_RightCANRange.getConfigurator().apply(m_LRCANRangeCNF);
        m_TopCANRange.getConfigurator().apply(m_TBCANRangeCNF);
        m_BottomCANRange.getConfigurator().apply(m_TBCANRangeCNF);

    }

    public void setSideRollerVelocity(double RPS){
        VelocityTorqueCurrentFOC control = new VelocityTorqueCurrentFOC(RPS);
        m_LeftRoller.setControl(control);
        m_RightRoller.setControl(new Follower(Constants.sIntake.dRightRoller, MotorAlignmentValue.Opposed));
    }

    public void setAlgaeVelocity(double RPS){
        VelocityTorqueCurrentFOC control = new VelocityTorqueCurrentFOC(RPS);
        m_Algae.setControl(control);
    }

    //RoationPerSecond
    public double getLeftRollerVelocity(){
        return m_LeftRoller.getVelocity().getValueAsDouble();
    }

    //RotationPerSecond
    public double getRightRollerVelocity(){
        return m_RightRoller.getVelocity().getValueAsDouble();
    }

    //Meters
    public double getAlgaeRollerPosition(){
        return m_Algae.getPosition().getValueAsDouble();
    }

    //Return whether the left CANRange detects an object
    public boolean getLeftCANRangeDetected(){
        return m_LeftCANRange.getIsDetected().asSupplier().get();
    }
    
    //Return whether the right CANRange detects an object
    public boolean getRightCANRangeDetected(){
        return m_RightCANRange.getIsDetected().asSupplier().get();
    }

    //Return whether the top CANRange detects an object
    public boolean getTopCANRangeDetected(){
        return m_TopCANRange.getIsDetected().asSupplier().get();
    }

    //Return whether the bottom CANRange detects an object
    public boolean getBottomCANRangeDetected(){
        return m_BottomCANRange.getIsDetected().asSupplier().get();
    }

    public void stopRightRoller(){
        m_RightRoller.stopMotor();
    }

    public void stopLeftRoller(){
        m_LeftRoller.stopMotor();
    }

    public void stopAlgaeMotor(){
        m_Algae.stopMotor();
    }
}
