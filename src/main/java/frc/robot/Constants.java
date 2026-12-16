package frc.robot;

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
    public class sElevator{
        //IDs
        public static final int dPivotLeader = 20;
        public static final int dPivotFollower = 21;        
        public static final int dExtensionLeader = 22;
        public static final int dExtensionFollower = 23;
        public static final int dWrist = 24;

        //PID
        public static final double pPivotS = 0; //TODO
        public static final double pPivotA = 0; //TODO
        public static final double pPivotV = 0; //TODO
        public static final double pPivotG = 0; //TODO
        public static final double pPivotP = 1; //TODO
        public static final double pPivotI = 0; //TODO
        public static final double pPivotD = 0; //TODO

        public static final double pExtensionS = 0; //TODO
        public static final double pExtensionA = 0; //TODO
        public static final double pExtensionV = 0; //TODO
        public static final double pExtensionG = 0; //TODO
        public static final double pExtensionP = 1; //TODO
        public static final double pExtensionI = 0; //TODO
        public static final double pExtensionD = 0; //TODO

        public static final double pWristS = 0; //TODO
        public static final double pWristA = 0; //TODO
        public static final double pWristV = 0; //TODO
        public static final double pWristG = 0; //TODO
        public static final double pWristP = 1; //TODO
        public static final double pWristI = 0; //TODO
        public static final double pWristD = 0; //TODO

        //MotionMagic
        public static final double mmPivotCruise = 0; //TODO
        public static final double mmPivotkA = 0; //TODO
        public static final double mmPivotkV = 0; //TODO

        public static final double mmExtensionCruise = 0; //TODO 
        public static final double mmExtensionkA = 0; //TODO
        public static final double mmExtensionkV = 0; //TODO

        public static final double mmWristCruise = 0; //TODO
        public static final double mmWristkA = 0; //TODO
        public static final double mmWristkV = 0; //TODO

        //Motor Configs
        public static final double cPivotGR = 120;
        public static final double cExtensionGR = 6;
        public static final double cWristGR = 106.4;

        public static final double cPivotStatorCL = 50; //TODO
        public static final double cExtensionStatorCL = 50; //TODO
        public static final double cWristStatorCL = 50; //TODO

        //Tolerances
        public static final double tPivot = 0.5; //TODO
        public static final double tExtension = 0.5; //TODO
        public static final double tWrist = 0.5; //TODO

        //Limits
        public static final double lPivotMin = 0; //Degrees //TODO
        public static final double lPivotMax = 15; //Degrees //TODO

        public static final double lExtensionMin = 0; //Meters //TODO
        public static final double lExtensionMax = 5; //Meters //TODO

        public static final double lWristMin = 0; //Degrees //TODO
        public static final double lWristMax = 15; //Degrees //TODO
        
        //Goals
        public static final double lPivotL1 = 0; //Degrees //TODO
        public static final double lPivotL2 = 0; //Degrees //TODO
        public static final double lPivolL3 = 0; //Degrees //TODO
        public static final double lPivotL4 = 0; //Degrees //TODO

        public static final double lExtensionL1 = 0; //Meters //TODO
        public static final double lExtensionL2 = 0; //Meters //TODO
        public static final double lExtensionL3 = 0; //Meters //TODO
        public static final double lExtensionL4 = 0; //Meters //TODO

        public static final double lWristL1 = 0; //Degrees //TODO
        public static final double lWristL23 = 0; //Degrees //TODO
        public static final double lWristL4 = 0; //Degrees //TODO

        //Misc
        public static final double kPivotRotationPerDegrees = 1; // Rotation/Degrees | How many degrees the pivot rotates when the motor does 1 full rotation  //TODO
        public static final double kExtensionRotationPerMeters = 1; //Rotation/Meters | How many meters the extension arm extends when the motor does 1 full rotation  //TODO
        public static final double kWristRotationPerDegrees = 1; // Rotation/Degrees | How many degrees the wrist rotates when the motor does 1 full rotation  //TODO
    }

    public class sEndEffector{
        //IDs
        public static final int dAlgaeRoller = 30;
        public static final int dLeftRoller = 31;
        public static final int dRightRoller = 32;

        public static final int dTopCANRange = 33;
        public static final int dLeftCANRange = 34;
        public static final int dRightCANRange = 35;
        public static final int dBottomCANRange = 36;

        //PID Gains
        public static final double pAlgaeS = 0; //TODO
        public static final double pAlgaeA = 0; //TODO
        public static final double pAlgaeV = 0; //TODO
        public static final double pAlgaeG = 0; //TODO
        public static final double pAlgaeP = 1; //TODO
        public static final double pAlgaeI = 0; //TODO
        public static final double pAlgaeD = 0; //TODO

        public static final double pRollerS = 0; //TODO
        public static final double pRollerA = 0; //TODO 
        public static final double pRollerV = 0; //TODO
        public static final double pRollerG = 0; //TODO
        public static final double pRollerP = 1; //TODO
        public static final double pRollerI = 0; //TODO
        public static final double pRollerD = 0; //TODO

        //Motor Configs
        public static final double cRollerGR = 10.5;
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
        public static final double gRollerIntake = 0.5; //Meters //TODO
        public static final double gAlgaeIntake = 0.5; //Meters //TODO

        //Misc
        public static final double kRollerRotationPerMeters = 1; //Rotation/Meters | Howmany meters the surface of the wheel travels when the motor does 1 full rotation. //TODO
        public static final double kAlgaeRotationPerMeters = 1; //Rotation/Meters | Howmany meters the surface of the wheel travels when the motor does 1 full rotation. //TODO
        
    }
}