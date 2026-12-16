package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.fasterxml.jackson.databind.ser.std.CalendarSerializer;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class EndEffector extends SubsystemBase{
    //Motors
    private TalonFX m_Algae = new TalonFX(Constants.sEndEffector.dAlgaeRoller);
    private TalonFX m_LeftRoller = new TalonFX(Constants.sEndEffector.dLeftRoller);
    private TalonFX m_RightRoller = new TalonFX(Constants.sEndEffector.dRightRoller);

    //Motor Configurations
    private TalonFXConfiguration m_AlgaeCNF = new TalonFXConfiguration();
    private TalonFXConfiguration m_RollerCNF = new TalonFXConfiguration();

    private Slot0Configs m_AlgaePID = m_AlgaeCNF.Slot0;
    private Slot0Configs m_RollerPID = m_RollerCNF.Slot0;

    //CANRanges
    private CANrange m_TopCANRange = new CANrange(Constants.sEndEffector.dTopCANRange);
    private CANrange m_LeftCANRange = new CANrange(Constants.sEndEffector.dLeftCANRange);
    private CANrange m_RightCANRange = new CANrange(Constants.sEndEffector.dRightCANRange);
    private CANrange m_BottomCANRange = new CANrange(Constants.sEndEffector.dBottomCANRange);

    //CANRange Configurations
    private CANrangeConfiguration m_LRCANRangeCNF = new CANrangeConfiguration();
    private CANrangeConfiguration m_TBCANRangeCNF = new CANrangeConfiguration();

    public EndEffector(){

        //CANRange Configs
        m_TBCANRangeCNF.ProximityParams.MinSignalStrengthForValidMeasurement = Constants.sEndEffector.rTBMinimumStrength;
        m_TBCANRangeCNF.ProximityParams.ProximityThreshold = Constants.sEndEffector.rTBDistanceThreshold;

        m_LRCANRangeCNF.ProximityParams.MinSignalStrengthForValidMeasurement = Constants.sEndEffector.rLRMinimumStrength;
        m_LRCANRangeCNF.ProximityParams.ProximityThreshold = Constants.sEndEffector.rLRDistanceThreshold;

        //Setting up PID values
        m_AlgaePID.kS = Constants.sEndEffector.pAlgaeS;
        m_AlgaePID.kA = Constants.sEndEffector.pAlgaeA;
        m_AlgaePID.kV = Constants.sEndEffector.pAlgaeV;
        m_AlgaePID.kG = Constants.sEndEffector.pAlgaeG;
        m_AlgaePID.kP = Constants.sEndEffector.pAlgaeP;
        m_AlgaePID.kI = Constants.sEndEffector.pAlgaeI;
        m_AlgaePID.kD = Constants.sEndEffector.pAlgaeD;

        m_RollerPID.kS = Constants.sEndEffector.pRollerS;
        m_RollerPID.kA = Constants.sEndEffector.pRollerA;
        m_RollerPID.kV = Constants.sEndEffector.pRollerV;
        m_RollerPID.kG = Constants.sEndEffector.pRollerG;
        m_RollerPID.kP = Constants.sEndEffector.pRollerP;
        m_RollerPID.kI = Constants.sEndEffector.pRollerI;
        m_RollerPID.kD = Constants.sEndEffector.pRollerD;

        //Applying configs
        m_Algae.getConfigurator().apply(m_AlgaeCNF);
        m_LeftRoller.getConfigurator().apply(m_RollerCNF);
        m_RightRoller.getConfigurator().apply(m_RollerCNF);

        m_LeftCANRange.getConfigurator().apply(m_LRCANRangeCNF);
        m_RightCANRange.getConfigurator().apply(m_LRCANRangeCNF);
        m_TopCANRange.getConfigurator().apply(m_TBCANRangeCNF);
        m_BottomCANRange.getConfigurator().apply(m_TBCANRangeCNF);

    }

    public void MoveSideRollers(double Meters){
        TorqueCurrentFOC control = new TorqueCurrentFOC(Meters * Constants.sEndEffector.kRollerRotationPerMeters);
        m_LeftRoller.setControl(control);
        m_RightRoller.setControl(new Follower(Constants.sEndEffector.dRightRoller, MotorAlignmentValue.Opposed));
    }

    public void MoveAlgaeRoller(double Meters){
        TorqueCurrentFOC control = new TorqueCurrentFOC(Meters * Constants.sEndEffector.kAlgaeRotationPerMeters);
        m_Algae.setControl(control);
    }

    //Meters
    public double getSideRollerPosition(){
        return m_LeftRoller.getPosition().getValueAsDouble() / Constants.sEndEffector.kRollerRotationPerMeters;
    }

    //Meters
    public double getAlgaeRollerPosition(){
        return m_Algae.getPosition().getValueAsDouble() / Constants.sEndEffector.kAlgaeRotationPerMeters;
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
}
