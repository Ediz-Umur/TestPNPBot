package frc.robot;

import java.util.List;
import java.util.Optional;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;

public class Vision{

    private static AprilTagFieldLayout FieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);
            
    private static Matrix<N3, N1> CurrentSTDDevs;

    public static void OdometryCycle(){
        for(int i = 0; i < Camera.getCameraCount(); i++){
            getVisionEstimates(i);
        }
    }   

    public static void getVisionEstimates(int cameraNum){
        PhotonCamera camera = Constants.sVision.cCameras[cameraNum].getCameraObject();
        PhotonPoseEstimator poseEstimator = Constants.sVision.cCameras[cameraNum].getPoseEstimator();
        Optional<EstimatedRobotPose> visEst = Optional.empty();
        for(PhotonPipelineResult result : camera.getAllUnreadResults()){
            visEst = poseEstimator.estimateCoprocMultiTagPose(result);
            if (visEst.isEmpty()){
                visEst = poseEstimator.estimateLowestAmbiguityPose(result);
            }

            setVisionSTDDevs(visEst, result.getTargets(), poseEstimator);
            visEst.ifPresent(est -> {
            Constants.drivetrain.addVisionMeasurement(est.estimatedPose.toPose2d(), result.getTimestampSeconds(), getCurrentStdDevs());
        });
    }
}
                                                
    private static void setVisionSTDDevs(Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets, PhotonPoseEstimator poseEstimator){
        boolean deletePose = false;
        if (estimatedPose.isEmpty()){
            CurrentSTDDevs = Constants.sVision.pSingleTag;
        } else {
            Matrix<N3, N1> estStdDevs = Constants.sVision.pSingleTag;
            int targetNum = 0;
            double avgDist = 0;                                
            
            //If the drivetrain is rotating too fast, reject the measurement
            if(Math.abs(Units.radiansPerSecondToRotationsPerMinute(Constants.drivetrain.getState().Speeds.omegaRadiansPerSecond)) > Constants.sVision.rMaxTurnSpeed) deletePose = true;

            for (PhotonTrackedTarget trg : targets){
                if (trg.poseAmbiguity > Constants.sVision.pMaxAmbiguity) deletePose = true;
                Optional<Pose3d> TagPose = poseEstimator.getFieldTags().getTagPose(trg.fiducialId);
                                
                if (TagPose.isEmpty()) continue;
                targetNum ++;
                avgDist += TagPose.get().toPose2d().getTranslation().getDistance(estimatedPose.get().estimatedPose.toPose2d().getTranslation());
            }
                                
            if (targetNum == 0){
                CurrentSTDDevs = Constants.sVision.pSingleTag;
            } else {
                avgDist /= targetNum;
                                
                if (targetNum > 1) CurrentSTDDevs = Constants.sVision.pMultitag;
                if (targetNum == 1 && avgDist > Constants.sVision.pAvgMaxDistance)
                    estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
                else estStdDevs = estStdDevs.times(1 + (avgDist * (avgDist / Constants.sVision.pStdPenalty)));
                                
                if (!deletePose) CurrentSTDDevs = estStdDevs;
                else CurrentSTDDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
            }
        }
    }                

    public static Matrix <N3, N1> getCurrentStdDevs(){
        return CurrentSTDDevs;
    }

    //Gets the local odometry off of the specified tag IDs
    public static boolean getLocalOdometry(int[] tagIDs){
        boolean anyTagFound = false;
        for(Camera c : Constants.sVision.cCameras){

            boolean getOdometry = false;
            PhotonCamera camera = c.getCameraObject();
            PhotonPoseEstimator poseEstimator = c.getPoseEstimator();
            Optional<EstimatedRobotPose> visEst = Optional.empty();

            for(PhotonPipelineResult result : camera.getAllUnreadResults()){
                for(int t = 0; t < result.getTargets().size(); t++){
                    for(int id : tagIDs){
                        if(result.getTargets().get(t).fiducialId == id) getOdometry = true;
                        else result.getTargets().remove(t);
                    }
                }
                if(getOdometry){
                    visEst = poseEstimator.estimateCoprocMultiTagPose(result);
                    if (visEst.isEmpty()){
                        visEst = poseEstimator.estimateLowestAmbiguityPose(result);
                    }

                    visEst.ifPresent(est -> {Constants.drivetrain.addVisionMeasurement(est.estimatedPose.toPose2d(), result.getTimestampSeconds(), VecBuilder.fill(0, 0, 0));});
                }
            }
            if (getOdometry) anyTagFound = true;
        }

        return anyTagFound;
    }
}