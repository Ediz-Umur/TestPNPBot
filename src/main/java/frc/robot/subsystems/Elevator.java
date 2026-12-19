package frc.robot.subsystems;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Elevator extends SubsystemBase{
    //Motors
    private TalonFX m_PivotLeader = new TalonFX(Constants.sElevator.dPivotLeader);
    private TalonFX m_PivotFollower = new TalonFX(Constants.sElevator.dPivotFollower);
    private TalonFX m_ExtensionLeader = new TalonFX(Constants.sElevator.dExtensionLeader);
    private TalonFX m_ExtensionFollower = new TalonFX(Constants.sElevator.dExtensionFollower);
    private TalonFX m_Wrist = new TalonFX(Constants.sElevator.dWrist);

    //Configurators
    private TalonFXConfiguration m_PivotCNF = new TalonFXConfiguration();
    private TalonFXConfiguration m_ExtensionCNF = new TalonFXConfiguration();
    private TalonFXConfiguration m_WristCNF = new TalonFXConfiguration();

    private Slot0Configs m_PivotPID = m_PivotCNF.Slot0;
    private Slot0Configs m_ExtensionPID = m_ExtensionCNF.Slot0;
    private Slot0Configs m_WristPID = m_WristCNF.Slot0;

    private MotionMagicConfigs m_PivotMM = m_PivotCNF.MotionMagic;
    private MotionMagicConfigs m_ExtensionMM = m_ExtensionCNF.MotionMagic;
    private MotionMagicConfigs m_WristMM = m_WristCNF.MotionMagic;

    public Elevator(){

        //PID Gains
        m_PivotPID.kS = Constants.sElevator.pPivotS;
        m_PivotPID.kA = Constants.sElevator.pPivotA;
        m_PivotPID.kV = Constants.sElevator.pPivotV;
        m_PivotPID.kG = Constants.sElevator.pPivotG;
        m_PivotPID.kP = Constants.sElevator.pPivotP;
        m_PivotPID.kI = Constants.sElevator.pPivotI;
        m_PivotPID.kD = Constants.sElevator.pPivotD;

        m_ExtensionPID.kS = Constants.sElevator.pExtensionS;
        m_ExtensionPID.kA = Constants.sElevator.pExtensionA;
        m_ExtensionPID.kV = Constants.sElevator.pExtensionV;
        m_ExtensionPID.kG = Constants.sElevator.pExtensionG;
        m_ExtensionPID.kP = Constants.sElevator.pExtensionP;
        m_ExtensionPID.kI = Constants.sElevator.pExtensionI;
        m_ExtensionPID.kD = Constants.sElevator.pExtensionD;

        m_WristPID.kS = Constants.sElevator.pWristS;
        m_WristPID.kA = Constants.sElevator.pWristA;
        m_WristPID.kV = Constants.sElevator.pWristV;
        m_WristPID.kG = Constants.sElevator.pWristG;
        m_WristPID.kP = Constants.sElevator.pWristP;
        m_WristPID.kI = Constants.sElevator.pWristI;
        m_WristPID.kD = Constants.sElevator.pWristD;

        //MotionMagic Gains
        m_PivotMM.MotionMagicCruiseVelocity = Constants.sElevator.mmPivotCruise;
        m_PivotMM.MotionMagicExpo_kA = Constants.sElevator.mmPivotkA;
        m_PivotMM.MotionMagicExpo_kV = Constants.sElevator.mmPivotkV;

        m_ExtensionMM.MotionMagicCruiseVelocity = Constants.sElevator.mmExtensionCruise;
        m_ExtensionMM.MotionMagicExpo_kA = Constants.sElevator.mmExtensionkA;
        m_ExtensionMM.MotionMagicExpo_kV = Constants.sElevator.mmExtensionkV;

        m_WristMM.MotionMagicCruiseVelocity = Constants.sElevator.mmWristCruise;
        m_WristMM.MotionMagicExpo_kA = Constants.sElevator.mmWristkA;
        m_WristMM.MotionMagicExpo_kV = Constants.sElevator.mmWristkV;


        m_PivotLeader.getConfigurator().apply(m_PivotCNF);
        m_PivotFollower.getConfigurator().apply(m_PivotCNF);
        
        m_ExtensionLeader.getConfigurator().apply(m_ExtensionCNF);
        m_ExtensionFollower.getConfigurator().apply(m_ExtensionCNF);

        m_Wrist.getConfigurator().apply(m_WristCNF);
    }

    public void setPivotRotation(double Degrees){
        MotionMagicExpoTorqueCurrentFOC control = new MotionMagicExpoTorqueCurrentFOC(Degrees * Constants.sElevator.kPivotRotationPerDegrees);
        m_PivotLeader.setControl(control);
        m_PivotFollower.setControl(new Follower(Constants.sElevator.dPivotLeader, MotorAlignmentValue.Aligned));
    }

    public void setExtensionDistance(double Meters){
        MotionMagicExpoTorqueCurrentFOC control = new MotionMagicExpoTorqueCurrentFOC(Meters * Constants.sElevator.kExtensionRotationPerMeters);
        m_ExtensionLeader.setControl(control);
        m_ExtensionFollower.setControl(new Follower(0, MotorAlignmentValue.Aligned));
    }

    public void setWristRotation(double Degrees){
        MotionMagicExpoTorqueCurrentFOC control = new MotionMagicExpoTorqueCurrentFOC(Degrees * Constants.sElevator.kWristRotationPerDegrees);
        m_Wrist.setControl(control);
    }

    //Returns DEGREES
    public double getPivotRotation(){
        return m_PivotLeader.getPosition().getValueAsDouble() / Constants.sElevator.kPivotRotationPerDegrees;
    }

    //Returns METERS
    public double getExtensionDistance(){
        return m_ExtensionLeader.getPosition().getValueAsDouble() / Constants.sElevator.kExtensionRotationPerMeters;
    }

    //Returns DEGREES
    public double getWristRotation(){
        return m_Wrist.getPosition().getValueAsDouble() / Constants.sElevator.kWristRotationPerDegrees;
    }

    public void stopPivot(){
        m_PivotLeader.stopMotor();
        m_PivotFollower.stopMotor();
    }

    public void stopExtension(){
        m_ExtensionLeader.stopMotor();
        m_ExtensionFollower.stopMotor();
    }

    public void stopWrist(){
        m_Wrist.stopMotor();
    }
}
