package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.Unit;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.EndEffector;

/*
     * Rules & Syntax for the Constants Folder
     *
     * RULES
     * PID Settings
     * 
     * P, I and D are the main things to change, 
     * since all of the other constants should not be changed
     * 
     * P is the proportional value for the error movement, so it grabs P percent (1 is 100%)
     * of the error to move. This should be the main way to change PID.
     * I is the integral, which just adds up all previous error then adds I percent (1 is 100%)
     * This is usually the last thing to change.
     * D is the derivative, which uses the derivative of the error, at D percent (1 is 100%)
     * This is the second best way to tune PID, and intuitively, makes the movement rate match the desired rate of change
     * 
     * S is the voltage to overcome friction
     * A is the amount of voltage needed to set acceleration to 1 m/s^2
     * V is the amount of voltage needed to set velocity to 1 m/s
     * G is the amount of voltage needed to negate the gravitational pull
     * 
     * 
     * Motion Magic Settings
     * 
     * Motion Magic is used to make the desired movement smoother, to ensure that 
     * there is less erratic movement
     * 
     * There are two types of motion magic: Position, which has a specific position (in rotations) to go, and Velocity, which has a set velocity goal (in rotations/second). 
     * All position motion magic uses MotionMagicExpoTorqueFOC
     * All velocity motion magic uses MotionMagicVelocityTorqueFOC
     * 
     * For position, there are 3 values:
     * Cruise, which is the maximum velocity of the profile during the movement (This can be set to 0 for unlimited speed cap)
     * kA, which is the voltage needed to get 1 rotations/second^2
     * kV, which is the voltage needed to get 1 rotations/second
     * 
     * For velocity, there are 2 values:
     * Acceleration, which is the final acceleration goal to reach
     * Jerk, which is how fast the mechanism will reach the max acceleration. But, this is not in seconds. 
     * Instead, think of it like   "The amount of acceleration added per second", so a jerk 10x the acceleration
     *(the default jerk), means that the max acceleration will be reached in 0.1 seconds, since you are
     * "adding" 10x the max acceleration per second.
     * 
     * 
     * As long as the robot or the electronics do not change, don't touch any device IDs
     * Any other miscellanious constants have their units and descriptions written on them.
     * 
     * OTHER COMMON WORDS:
     * 
     * GearRatio
     * The ratio of movement between the motor and mechanism, motor and encoder, or encoder and mechanism
     * Simply, it is the number of times the motor / encoder have to rotate for the encoder / mechanism to fully rotate once. Numbers higher than 1 is a reduction, smaller is a step-up
     * If there is no encoder, the GR is always Motor --> Mechanism and the value will simple say (___GearRatio)
     * If there is an encoder, there are two GRs: Motor --> Encoder (___GearRatioMtE) and Encoder --> Mechanism (___GearRatioEtMc)
     * 
     * CurrentLimit
     * The maximum amount of voltage that can go to the piece in question, in Volts
     * 
     * Tolerance
     * The amount of error (±) that the code can accept away from the target speed to consider it a valid value (speed or position)
     * 
     * SYNTAX
     * 
     * Lowercase items are the objects created by the folder
     * "s" are for the classes, or "subsystems", of the constants/mechanisms
     * "d" is for Device ID
     * "f" is for CANCoder gains
     * "r" is for CANRange gains
     * "p" is for PID gains
     * "mm" is for Motion Magic gains
     * "i" is for SysID gains
     * "s" (in a class) is for state-space gains
     * "c" is for other motor configs
     * "t" is for error tolerances
     * "l" is for limits for the motor, either velocity or position 
     * "k" is for miscellanious constants
     * If there is no letter at the start (like the limelight constants), it is because there is no good way to separate them. 
     * 
     * There is a separate naming scheme for the Vision system specifically, since its so differentİ
     * "d" is for stardard deviation calculations
     * "c" is for camera specifics
     * "r" is for Apriltag rejection
     * 
     * Every word in a constant starts with a capital letter and acronyms have all letters capitalized.
*/

public class Constants{

    public static final Arm arm = new Arm();
    public static final EndEffector endEffector = new EndEffector();
    public static final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    
    public class sVision{
        //Camera Specifics
        public static final AprilTagFieldLayout field = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeAndyMark); //TODO ESK WHETHER THIS IS ANDYMARK OR WELDED

        public static final Camera[] cCameras = {
            new Camera("Tavuk", 0.026, -0.324, 0.411, 0, -25, -90, field),
            new Camera("Karga", 0.026, 0.324, 0.411, 0, -25, 90, field),
            new Camera("Ordek", 0.333, 0, 0.203, 0, -15, 3.5, field)
        };

        /* 

        public static final String[] cCameraNames = {"Tavuk", "Karga", "Ordek"};
        public static final Transform3d[] cRobotToCameraPositions = {
            new Transform3d(new Translation3d(0.026,-0.324,0.411), new Rotation3d(0, -Units.degreesToRadians(25), -Units.degreesToRadians(90))),
            new Transform3d(new Translation3d(0.026,0.324,0.411), new Rotation3d(0, -Units.degreesToRadians(25), Units.degreesToRadians(90))),
            new Transform3d(new Translation3d(0.333, 0, 0.203), new Rotation3d(0, -Units.degreesToRadians(15), Units.degreesToRadians(3.5)))
        };

        */

        //Pose Estimator
        public final static Matrix<N3, N1> pSingleTag = VecBuilder.fill(1.1, 1.1, 1.5);
        public final static Matrix<N3, N1> pMultitag = VecBuilder.fill(0.7, 0.7, 0.9);

        public final static double pAvgMaxDistance = 4; //How far the avgDist has to be for a 1 tag pose before the pose is trashed
        public final static double pStdPenalty = 30; //How much the Std dev is increased for 1 tag poses (LOWER MEANS MORE PENALTY)

        public final static double pMaxAmbiguity = 0.2; //THe maximum ambiguity in a target before the pose estimate is trashed

        //Apriltag Rejection
        public static final double rMaxTurnSpeed = 30; //RotationsPerMinute
        public static final double rMaxAmbiguity = 0.9; //Percent (1 is 100%) | The maximum amount of ambiguity that is accepted
    }

    public class sArm{
        //IDs
        public static final int dPivotLeader = 20;
        public static final int dPivotFollower = 21;        
        public static final int dElevatorLeader = 22;
        public static final int dElevatorFollower = 23;
        public static final int dWrist = 24;

        //PID
        public static final double pPivotS = 4.75;
        public static final double pPivotA = 0; //TODO
        public static final double pPivotV = 0; //TODO
        public static final double pPivotG = 7.75;
        public static final double pPivotP = 3000;
        public static final double pPivotI = 0; //TODO
        public static final double pPivotD = 400;

        public static final double pElevatorS = 6.25;
        public static final double pElevatorA = 0;
        public static final double pElevatorV = 0;
        public static final double pElevatorG = 17.75;
        public static final double pElevatorP = 1500;
        public static final double pElevatorI = 0;
        public static final double pElevatorD = 47.5;

        public static final double pElevatorS1 = 6.25;
        public static final double pElevatorA1 = 0;
        public static final double pElevatorV1 = 0;
        public static final double pElevatorG1 = 0;
        public static final double pElevatorP1 = 100;
        public static final double pElevatorI1 = 0;
        public static final double pElevatorD1 = 20;

        public static final double pWristS = 0.25;
        public static final double pWristA = 0;
        public static final double pWristV = 0;
        public static final double pWristG = 4.35;
        public static final double pWristP = 1000;
        public static final double pWristI = 0;
        public static final double pWristD = 30;

        //MotionMagic
        public static final double mmPivotCruise = 0; //TODO
        public static final double mmPivotkA = 0; //TODO
        public static final double mmPivotkV = 0; //TODO

        public static final double mmElevatorCruise = 0; //TODO 
        public static final double mmElevatorkA = 0; //TODO
        public static final double mmElevatorkV = 0; //TODO

        public static final double mmWristCruise = 0; //TODO
        public static final double mmWristkA = 0; //TODO
        public static final double mmWristkV = 0; //TODO

        //Motor Configs
        public static final double cPivotGR = 120;
        public static final double cElevatorGR = 6;
        public static final double cWristGR = 59.85;

        public static final double cPivotStatorCL = 50; //TODO
        public static final double cElevatorStatorCL = 50; //TODO
        public static final double cWristStatorCL = 50; //TODO

        //Tolerances
        public static final double tPivot = 0.5; //TODO
        public static final double tElevator = 0.5; //TODO
        public static final double tWrist = 0.5; //TODO

        //Limits
        public static final double lPivotMin = 0; //Degrees
        public static final double lPivotMax = 95; //Degrees

        public static final double lElevatorMin = 0; //Meters //TODO
        public static final double lElevatorMax = 5; //Meters //TODO

        public static final double lWristMin = 0; //Degrees //TODO
        public static final double lWristMax = 15; //Degrees //TODO
        
        //Goals
        public static final double gPivotL1 = 0; //Degrees //TODO
        public static final double gPivotL2 = 0; //Degrees //TODO
        public static final double gPivolL3 = 0; //Degrees //TODO
        public static final double gPivotL4 = 0; //Degrees //TODO
        public static final double gPivotGround = 0; //Degrees //TODO
        public static final double gPivotStart = 0; //Degrees //TODO

        public static final double gElevatorL1 = 0; //Meters //TODO
        public static final double gElevatorL2 = 0; //Meters //TODO
        public static final double gElevatorL3 = 0; //Meters //TODO
        public static final double gElevatorL4 = 0; //Meters //TODO
        public static final double gElevatorGround = 0; //Meters //TODO
        public static final double gElevatorStart = 0; //Meters //TODO

        public static final double gWristL1 = 0; //Degrees //TODO
        public static final double gWristL23 = 0; //Degrees //TODO
        public static final double gWristL4 = 0; //Degrees //TODO
        public static final double gWristGround = 0; //Degrees //TODO
        public static final double gWristStart = 0; //Degrees //TODO

        //Misc
        public static final double kElevatorDrumRadius = Units.inchesToMeters(0.8755); //Meters | The radius of the drum wheel
    }

    public class sEndEffector{
        //IDs
        public static final int dAlgaeRoller = 30;
        public static final int dRightRoller = 31;
        public static final int dLeftRoller = 32;

        public static final int dTopCANRange = 33;
        public static final int dRightCANRange = 34;
        public static final int dLeftCANRange = 35;
        public static final int dBottomCANRange = 36;

        //PID Gains
        public static final double pAlgaeS = 0.215;
        public static final double pAlgaeA = 0;
        public static final double pAlgaeV = 1.15;
        public static final double pAlgaeG = 0;
        public static final double pAlgaeP = 3.6;
        public static final double pAlgaeI = 0;
        public static final double pAlgaeD = 0;

        public static final double pRollerS = 3.6;
        public static final double pRollerA = 0; 
        public static final double pRollerV = 0;
        public static final double pRollerG = 0;
        public static final double pRollerP = 30;
        public static final double pRollerI = 0;
        public static final double pRollerD = 0;

        //Motor Configs
        public static final double cRollerGR = 9.85;
        public static final double cAlgaeGR = 3.5;

        public static final double cRollerStatorCL = 50; //TODO
        public static final double cAlgaeStatorCL = 50; //TODO

        //CANRange Configs
        public static final double rLRMinimumStrength = 2000; //Signal Strength | The minimum signal accepted from a CANRange to be considered a real value //TODO
        public static final double rLRDistanceThreshold = 0.5; //Meters | The threshold for detection, any detection below this number is a candidate for a detection trigger. //TODO

        public static final double rTBMinimumStrength = 2000; //Signal Strength | The minimum signal accepted from a CANRange to be considered a real value //TODO
        public static final double rTBDistanceThreshold = 0.5; //Meters | The threshold for detection, any detection below this number is a candidate for a detection trigger. //TODO

        //Tolerances
        public static final double tRollerPosition = 0.1; //Meters //TODO
        public static final double tAlgaePosition = 0.1; //Meters //TODO

        //Goals
        public static final double gRollerVelocity = 5; //Meters //TODO
        public static final double gAlgaeVelocity = 5; //Meters //TODO

        //Misc


    }
}