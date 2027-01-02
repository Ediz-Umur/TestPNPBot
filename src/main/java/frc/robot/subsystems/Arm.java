package frc.robot.subsystems;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Arm extends SubsystemBase{
    //Motors
    private TalonFX m_PivotLeader = new TalonFX(Constants.sArm.dPivotLeader);
    private TalonFX m_PivotFollower = new TalonFX(Constants.sArm.dPivotFollower);
    private TalonFX m_ElevatorLeader = new TalonFX(Constants.sArm.dElevatorLeader);
    private TalonFX m_ElevatorFollower = new TalonFX(Constants.sArm.dElevatorFollower);
    private TalonFX m_Wrist = new TalonFX(Constants.sArm.dWrist);

    //Configurators
    private TalonFXConfiguration m_PivotCNF = new TalonFXConfiguration();
    private TalonFXConfiguration m_ElevatorCNF = new TalonFXConfiguration();
    private TalonFXConfiguration m_WristCNF = new TalonFXConfiguration();

    private Slot0Configs m_PivotPID = m_PivotCNF.Slot0;
    private Slot0Configs m_ElevatorPID = m_ElevatorCNF.Slot0;
    private Slot1Configs m_ElevatorPIDS1 = m_ElevatorCNF.Slot1;
    private Slot0Configs m_WristPID = m_WristCNF.Slot0;

    private MotionMagicConfigs m_PivotMM = m_PivotCNF.MotionMagic;
    private MotionMagicConfigs m_ElevatorMM = m_ElevatorCNF.MotionMagic;
    private MotionMagicConfigs m_WristMM = m_WristCNF.MotionMagic;

    public Arm(){

        //Setting up motor values
        m_PivotCNF.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        m_PivotCNF.Feedback.SensorToMechanismRatio = Constants.sArm.cPivotGR;
        m_ElevatorCNF.Feedback.SensorToMechanismRatio = Constants.sArm.cElevatorGR;
        m_WristCNF.Feedback.SensorToMechanismRatio = Constants.sArm.cWristGR;

        m_PivotCNF.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        m_ElevatorCNF.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        m_WristCNF.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        //PID Gains
        m_PivotPID.kS = Constants.sArm.pPivotS;
        m_PivotPID.kA = Constants.sArm.pPivotA;
        m_PivotPID.kV = Constants.sArm.pPivotV;
        m_PivotPID.kG = Constants.sArm.pPivotG;
        m_PivotPID.kP = Constants.sArm.pPivotP;
        m_PivotPID.kI = Constants.sArm.pPivotI;
        m_PivotPID.kD = Constants.sArm.pPivotD;
        m_PivotPID.GravityType = GravityTypeValue.Arm_Cosine;

        m_ElevatorPID.kS = Constants.sArm.pElevatorS;
        m_ElevatorPID.kA = Constants.sArm.pElevatorA;
        m_ElevatorPID.kV = Constants.sArm.pElevatorV;
        m_ElevatorPID.kG = Constants.sArm.pElevatorG;
        m_ElevatorPID.kP = Constants.sArm.pElevatorP;
        m_ElevatorPID.kI = Constants.sArm.pElevatorI;
        m_ElevatorPID.kD = Constants.sArm.pElevatorD;

        m_ElevatorPIDS1.kS = Constants.sArm.pElevatorS1;
        m_ElevatorPIDS1.kA = Constants.sArm.pElevatorA1;
        m_ElevatorPIDS1.kV = Constants.sArm.pElevatorV1;
        m_ElevatorPIDS1.kG = Constants.sArm.pElevatorG1;
        m_ElevatorPIDS1.kP = Constants.sArm.pElevatorP1;
        m_ElevatorPIDS1.kI = Constants.sArm.pElevatorI1;
        m_ElevatorPIDS1.kD = Constants.sArm.pElevatorD1;

        m_WristPID.kS = Constants.sArm.pWristS;
        m_WristPID.kA = Constants.sArm.pWristA;
        m_WristPID.kV = Constants.sArm.pWristV;
        m_WristPID.kG = Constants.sArm.pWristG;
        m_WristPID.kP = Constants.sArm.pWristP;
        m_WristPID.kI = Constants.sArm.pWristI;
        m_WristPID.kD = Constants.sArm.pWristD;
        m_WristPID.GravityType = GravityTypeValue.Arm_Cosine;

        //MotionMagic Gains
        m_PivotMM.MotionMagicCruiseVelocity = Constants.sArm.mmPivotCruise;
        m_PivotMM.MotionMagicExpo_kA = Constants.sArm.mmPivotkA;
        m_PivotMM.MotionMagicExpo_kV = Constants.sArm.mmPivotkV;

        m_ElevatorMM.MotionMagicCruiseVelocity = Constants.sArm.mmElevatorCruise;
        m_ElevatorMM.MotionMagicExpo_kA = Constants.sArm.mmElevatorkA;
        m_ElevatorMM.MotionMagicExpo_kV = Constants.sArm.mmElevatorkV;

        m_WristMM.MotionMagicCruiseVelocity = Constants.sArm.mmWristCruise;
        m_WristMM.MotionMagicExpo_kA = Constants.sArm.mmWristkA;
        m_WristMM.MotionMagicExpo_kV = Constants.sArm.mmWristkV;

        m_PivotLeader.getConfigurator().apply(m_PivotCNF);
        m_PivotFollower.getConfigurator().apply(m_PivotCNF);
        
        m_ElevatorLeader.getConfigurator().apply(m_ElevatorCNF);
        m_ElevatorFollower.getConfigurator().apply(m_ElevatorCNF);

        m_Wrist.getConfigurator().apply(m_WristCNF);
    }

    public void setPivotRotation(double Degrees){
        PositionTorqueCurrentFOC control = new PositionTorqueCurrentFOC(Degrees / 360);
        m_PivotLeader.setControl(control);
        m_PivotFollower.setControl(new Follower(Constants.sArm.dPivotLeader, MotorAlignmentValue.Aligned));
    }

    public void setElevatorDistance(double Meters, int slot){
        MotionMagicExpoTorqueCurrentFOC control = new MotionMagicExpoTorqueCurrentFOC(Meters / (2 * Math.PI * Constants.sArm.kElevatorDrumRadius)).withSlot(slot);
        m_ElevatorLeader.setControl(control);
        m_ElevatorFollower.setControl(new Follower(0, MotorAlignmentValue.Aligned));
    }

    public void setWristRotation(double Degrees){
        PositionTorqueCurrentFOC control = new PositionTorqueCurrentFOC(Degrees / 360);
        m_Wrist.setControl(control);
    }

    //Returns DEGREES
    public double getPivotRotation(){
        return m_PivotLeader.getPosition().getValueAsDouble() * 360;
    }

    //Returns METERS
    public double getElevatorDistance(){
        return m_ElevatorLeader.getPosition().getValueAsDouble() * 2 * Math.PI * Constants.sArm.kElevatorDrumRadius;
    }

    //Returns DEGREES
    public double getWristRotation(){
        return m_Wrist.getPosition().getValueAsDouble() * 360;
    }

    public void stopPivot(){
        m_PivotLeader.stopMotor();
        m_PivotFollower.stopMotor();
    }

    public void stopElevator(){
        m_ElevatorLeader.stopMotor();
        m_ElevatorFollower.stopMotor();
    }

    public void stopWrist(){
        m_Wrist.stopMotor();
    }

    public void setPivotEncoderPosition(double degrees){
        m_PivotLeader.setPosition(degrees / 360);
        m_PivotFollower.setPosition(degrees / 360);
    }

    public void setElevatorEncoderPosition(double meters){
        m_ElevatorLeader.setPosition(meters / (2 * Math.PI * Constants.sArm.kElevatorDrumRadius));
        m_ElevatorFollower.setPosition(meters / (2 * Math.PI * Constants.sArm.kElevatorDrumRadius));
    }

    public void setWristEncoderPosition(double degrees){
        m_Wrist.setPosition(degrees / 360);
    }
}